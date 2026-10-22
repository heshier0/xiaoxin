#!/usr/bin/env python3

import json
import math
import time
from enum import Enum

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def quaternion_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def marker_normal_yaw(q):
    """返回 ArUco 正面法向量在 base_link XY 平面的航向角。"""
    normal_x = 2.0 * (q.x * q.z + q.w * q.y)
    normal_y = 2.0 * (q.y * q.z - q.w * q.x)
    if math.hypot(normal_x, normal_y) < 1e-6:
        raise ValueError('marker normal is perpendicular to base_link XY plane')
    return math.atan2(normal_y, normal_x)


def yaw_correction_weight(marker_x, near_m, far_m):
    """远处不用法向角，靠近目标距离后再混入码平面朝向。"""
    x = abs(float(marker_x))
    near_m = float(near_m)
    far_m = max(near_m + 1e-6, float(far_m))
    if x <= near_m:
        return 1.0
    if x >= far_m:
        return 0.0
    return (far_m - x) / (far_m - near_m)


def front_approach_command(
        marker_x, marker_y, normal_yaw, target_x, target_y,
        target_normal_yaw, k_x, k_y, k_yaw,
        min_speed, max_forward_speed, max_reverse_speed, max_angular_speed,
        drive_bearing_tol_rad=0.18, drive_yaw_tol_rad=0.20,
        align_angular_speed=0.12, yaw_mix_near_m=0.75, yaw_mix_far_m=1.05):
    """计算前置相机面对充电桩时的视觉对准速度。

    远处只把相机对准码再前进；码平面法向等靠近后再纠，避免和方位打架。
    仅当方位偏差很大时才原地转；中等横向偏差允许边走边纠，避免在桩前空转。
    """
    x_error = float(marker_x) - float(target_x)
    y_error = float(marker_y) - float(target_y)
    yaw_error = normalize_angle(float(normal_yaw) - float(target_normal_yaw))
    bearing_error = math.atan2(y_error, max(0.05, abs(float(marker_x))))
    yaw_weight = yaw_correction_weight(marker_x, yaw_mix_near_m, yaw_mix_far_m)
    needs_align = abs(bearing_error) > float(drive_bearing_tol_rad)
    if yaw_weight >= 0.99 and abs(yaw_error) > float(drive_yaw_tol_rad):
        needs_align = True
    if needs_align:
        linear = 0.0
        max_yaw_rate = abs(float(align_angular_speed))
    else:
        linear = float(k_x) * x_error
        if abs(linear) > 1e-6 and abs(linear) < float(min_speed):
            linear = math.copysign(float(min_speed), linear)
        linear = max(
            -abs(float(max_reverse_speed)),
            min(float(max_forward_speed), linear))
        max_yaw_rate = abs(float(max_angular_speed))
    angular = float(k_y) * bearing_error + yaw_weight * float(k_yaw) * yaw_error
    angular = max(-max_yaw_rate, min(max_yaw_rate, angular))
    return linear, angular, x_error, y_error, yaw_error


def ready_for_blind_turn(
        y_error, y_tol, marker_x=0.0, max_marker_x=2.2,
        target_x=0.65, x_tol=0.18):
    """视觉闭环收到转身点后再转 180°：横向放宽，前后也要够近。"""
    if abs(float(marker_x)) > abs(float(max_marker_x)):
        return False
    if abs(float(y_error)) > abs(float(y_tol)):
        return False
    return float(marker_x) <= float(target_x) + abs(float(x_tol))


def reverse_limit_from_marker(
        marker_x, target_marker_x, calibrated_reverse,
        extra_m=0.10, max_m=1.20):
    """按转身时的码距计算倒车行程。

    (target_marker_x - calibrated_reverse) 是触点咬合时 base_link 到码的剩余距离。
    在更远处转身就必须多倒这么多，否则会停在桩前几十厘米。
    """
    offset = float(target_marker_x) - float(calibrated_reverse)
    needed = abs(float(marker_x)) - offset + abs(float(extra_m))
    needed = max(float(calibrated_reverse), needed)
    return min(abs(float(max_m)), max(0.05, needed))


def odom_approach_distance_if_safe(
        marker_x, marker_y, marker_yaw, target_x,
        max_distance, y_tolerance, yaw_tolerance):
    """视觉近距丢失时，只允许从已对准姿态继续前进有限距离。"""
    remaining = float(marker_x) - float(target_x)
    if not 0.0 < remaining <= abs(float(max_distance)):
        return None
    if abs(float(marker_y)) > abs(float(y_tolerance)):
        return None
    if abs(normalize_angle(float(marker_yaw))) > abs(float(yaw_tolerance)):
        return None
    return remaining


def odom_approach_stall_action(
        distance, last_progress, seconds_without_progress,
        progress_epsilon, stall_sec):
    """检测接近停滞；能否转身由当前桩位决定，不能用本阶段行程代替。"""
    if float(distance) >= float(last_progress) + abs(float(progress_epsilon)):
        return 'progress'
    if float(seconds_without_progress) < float(stall_sec):
        return 'wait'
    return 'blocked'


def signal_stable_since(started_at, now, duration):
    return (
        started_at is not None
        and float(now) - float(started_at) >= float(duration)
    )


def search_center_from_marker(current_yaw, last_state):
    """用最后一次码的相对位姿，得到搜索扫掠中心和起始转向。"""
    direction = 1.0
    center = current_yaw
    if last_state is None:
        return center, direction
    marker_x = float(last_state[0])
    marker_y = float(last_state[1])
    direction = 1.0 if marker_y >= 0.0 else -1.0
    bearing = math.atan2(marker_y, max(0.05, abs(marker_x)))
    if current_yaw is not None:
        center = normalize_angle(current_yaw + bearing)
    return center, direction


def expanding_search_step(
        current_yaw, center_yaw, amplitude, direction,
        angular_speed, max_amplitude, amplitude_step):
    """绕 search_center 做逐渐扩大的左右扫掠，返回 (wz, direction, amplitude)。"""
    yaw_rate = abs(float(angular_speed))
    if current_yaw is None or center_yaw is None:
        return float(direction) * yaw_rate, float(direction), float(amplitude)
    error = normalize_angle(float(current_yaw) - float(center_yaw))
    new_direction = float(direction)
    new_amplitude = float(amplitude)
    limit = abs(float(amplitude))
    if new_direction > 0.0 and error >= limit:
        new_direction = -1.0
        new_amplitude = min(float(max_amplitude), limit + abs(float(amplitude_step)))
    elif new_direction < 0.0 and error <= -limit:
        new_direction = 1.0
        new_amplitude = min(float(max_amplitude), limit + abs(float(amplitude_step)))
    return new_direction * yaw_rate, new_direction, new_amplitude


class RelativePoseEkf:
    """用底盘速度短时预测 marker 在 base_link 中的相对位姿。"""

    def __init__(self, q_xy, q_yaw, r_xy, r_yaw):
        self.state = None
        self.covariance = np.eye(3, dtype=np.float64)
        self.process_noise = np.diag([q_xy, q_xy, q_yaw]).astype(np.float64)
        self.measurement_noise = np.diag([r_xy, r_xy, r_yaw]).astype(np.float64)

    def reset(self):
        self.state = None
        self.covariance = np.eye(3, dtype=np.float64)

    def update(self, measurement):
        measurement = np.asarray(measurement, dtype=np.float64).reshape(3)
        measurement[2] = normalize_angle(measurement[2])
        if self.state is None:
            self.state = measurement.copy()
            self.covariance = self.measurement_noise.copy()
            return self.state.copy()
        innovation = measurement - self.state
        innovation[2] = normalize_angle(innovation[2])
        innovation_covariance = self.covariance + self.measurement_noise
        gain = self.covariance @ np.linalg.inv(innovation_covariance)
        self.state = self.state + gain @ innovation
        self.state[2] = normalize_angle(self.state[2])
        self.covariance = (np.eye(3) - gain) @ self.covariance
        return self.state.copy()

    def predict(self, linear_speed, angular_speed, dt):
        if self.state is None or dt <= 0.0:
            return None
        dt = min(float(dt), 0.2)
        x, y, yaw = self.state
        v = float(linear_speed)
        w = float(angular_speed)
        self.state = np.array([
            x + (-v + w * y) * dt,
            y - w * x * dt,
            normalize_angle(yaw - w * dt),
        ])
        transition = np.array([
            [1.0, w * dt, 0.0],
            [-w * dt, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ])
        self.covariance = (
            transition @ self.covariance @ transition.T + self.process_noise * dt)
        return self.state.copy()


class DockingState(Enum):
    IDLE = 'IDLE'
    SEARCH_ARUCO = 'SEARCH_ARUCO'
    VISUAL_APPROACH = 'VISUAL_APPROACH'
    ODOM_APPROACH = 'ODOM_APPROACH'
    TURN_TO_DOCK = 'TURN_TO_DOCK'
    BACK_IN_CONTACT = 'BACK_IN_CONTACT'
    CONTACT_CREEP = 'CONTACT_CREEP'
    RETRY_FORWARD = 'RETRY_FORWARD'
    TURN_TO_MARKER = 'TURN_TO_MARKER'
    CHARGING = 'CHARGING'
    LEAVE_CHARGER = 'LEAVE_CHARGER'
    FAILED = 'FAILED'


class AutoDockingNode(Node):
    """前置 camera_lower + ArUco 的近距离自动回充控制器。"""

    ACTIVE_STATES = {
        DockingState.SEARCH_ARUCO,
        DockingState.VISUAL_APPROACH,
        DockingState.ODOM_APPROACH,
        DockingState.TURN_TO_DOCK,
        DockingState.BACK_IN_CONTACT,
        DockingState.CONTACT_CREEP,
        DockingState.RETRY_FORWARD,
        DockingState.TURN_TO_MARKER,
    }

    def __init__(self):
        super().__init__('auto_docking_node')
        defaults = {
            'calibration_confirmed': False,
            'marker_pose_topic': '/docking/marker_pose',
            'base_frame': 'base_link',
            'odom_topic': '/odom',
            'cmd_vel_topic': '/cmd_vel_alignment',
            'charge_contact_topic': '/charging_contact',
            'battery_topic': '/battery_state',
            'alarm_topic': '/alarm_state',
            'target_marker_x_m': 0.65,
            'target_marker_y_m': 0.0,
            'target_normal_yaw_rad': math.pi,
            'final_x_tol_m': 0.035,
            'final_y_tol_m': 0.025,
            'final_yaw_tol_rad': 0.05236,
            'turn_y_tol_m': 0.12,
            'turn_x_tol_m': 0.18,
            'turn_max_marker_x_m': 2.2,
            'alignment_hold_sec': 0.2,
            'k_x': 0.45,
            'k_y': 1.2,
            'k_yaw': 1.5,
            'min_approach_speed': 0.02,
            'max_forward_speed': 0.10,
            'max_approach_reverse_speed': 0.04,
            'max_angular_speed': 0.18,
            'align_angular_speed': 0.14,
            'drive_bearing_tol_rad': 0.18,
            'drive_yaw_tol_rad': 0.20,
            'yaw_mix_near_m': 0.75,
            'yaw_mix_far_m': 1.05,
            'slow_down_yaw_rad': 0.25,
            'visual_hold_sec': 0.20,
            'visual_abort_sec': 0.70,
            'visual_approach_timeout_sec': 20.0,
            'odom_approach_speed': 0.035,
            'odom_approach_max_distance_m': 0.70,
            'odom_approach_y_tol_m': 0.12,
            'odom_approach_yaw_tol_rad': 0.18,
            'odom_approach_timeout_sec': 24.0,
            'odom_approach_stall_sec': 2.0,
            'odom_approach_progress_epsilon_m': 0.01,
            'search_angular_speed': 0.22,
            'search_switch_sec': 1.6,
            'search_timeout_sec': 20.0,
            'search_look_ahead_sec': 0.3,
            'search_initial_amplitude_rad': 0.50,
            'search_max_amplitude_rad': 3.1416,
            'search_amplitude_step_rad': 0.50,
            'turn_yaw_tolerance': 0.025,
            'turn_settle_sec': 0.30,
            'turn_min_speed': 0.06,
            'turn_max_speed': 0.28,
            'blind_reverse_distance_m': 0.30,
            'contact_creep_distance_m': 0.08,
            'reverse_contact_extra_m': 0.18,
            'max_reverse_distance_m': 1.20,
            'blind_reverse_speed': 0.05,
            'contact_creep_speed': 0.025,
            'blind_reverse_timeout_sec': 10.0,
            'contact_creep_timeout_sec': 5.0,
            'yaw_hold_gain': 0.70,
            'yaw_hold_max': 0.08,
            'charge_confirm_sec': 1.0,
            'charge_release_sec': 0.5,
            'max_retries': 3,
            'retry_forward_speed': 0.10,
            'retry_clearance_m': 0.20,
            'retry_timeout_sec': 6.0,
            'leave_speed': 0.10,
            'leave_distance': 0.45,
            'leave_timeout': 7.0,
            'auto_start_on_low_battery': False,
            'low_battery_threshold': 0.20,
            'low_battery_hysteresis': 0.05,
            'low_battery_request_period_sec': 30.0,
            'ekf_q_xy': 0.0008,
            'ekf_q_yaw': 0.0015,
            'ekf_r_xy': 0.0015,
            'ekf_r_yaw': 0.0040,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        for name in defaults:
            setattr(self, name, self.get_parameter(name).value)

        if float(self.visual_hold_sec) > float(self.visual_abort_sec):
            raise ValueError('visual_hold_sec must not exceed visual_abort_sec')
        if float(self.search_look_ahead_sec) >= float(self.search_timeout_sec):
            raise ValueError('search_look_ahead_sec must be less than search_timeout_sec')
        if float(self.visual_approach_timeout_sec) <= 0.0:
            raise ValueError('visual_approach_timeout_sec must be positive')
        if float(self.odom_approach_speed) <= 0.0:
            raise ValueError('odom_approach_speed must be positive')
        if float(self.blind_reverse_distance_m) <= 0.0:
            raise ValueError('blind_reverse_distance_m must be positive')
        if float(self.contact_creep_distance_m) >= float(self.blind_reverse_distance_m):
            raise ValueError('contact_creep_distance_m must be less than blind_reverse_distance_m')
        if float(self.max_reverse_distance_m) < float(self.blind_reverse_distance_m):
            raise ValueError('max_reverse_distance_m must be >= blind_reverse_distance_m')
        if float(self.reverse_contact_extra_m) < 0.0:
            raise ValueError('reverse_contact_extra_m must be non-negative')
        if float(self.yaw_mix_far_m) <= float(self.yaw_mix_near_m):
            raise ValueError('yaw_mix_far_m must be greater than yaw_mix_near_m')

        self.state = DockingState.IDLE
        self.state_started = time.monotonic()
        self.odom_pose = None
        self.odom_linear = 0.0
        self.odom_angular = 0.0
        self.last_predict_time = time.monotonic()
        self.last_visual_time = float('-inf')
        self.last_odom_time = float('-inf')
        self.last_marker_stamp = 0
        self.visual_lock_started = None
        self.visual_lock_samples = 0
        self.aligned_since = None
        self.turn_target_yaw = None
        self.turn_aligned_since = None
        self.motion_start_xy = None
        self.reverse_travel = 0.0
        self.odom_approach_distance = 0.0
        self.odom_approach_target_yaw = None
        self.odom_approach_last_progress = 0.0
        self.odom_approach_last_progress_time = time.monotonic()
        self.reverse_limit_m = float(self.blind_reverse_distance_m)
        self.retry_target_distance = 0.0
        self.retry_count = 0
        self.search_direction = 1.0
        self.search_switch_time = self.state_started
        self.search_center_yaw = None
        self.search_amplitude = 0.30
        self.contact_sources = {'contact': None, 'battery': None, 'alarm': None}
        self.charge_active_since = None
        self.charge_inactive_since = time.monotonic()
        self.low_battery_latched = False
        self.last_low_battery_request = float('-inf')
        self._last_control_log = 0.0

        self.filter = RelativePoseEkf(
            float(self.ekf_q_xy), float(self.ekf_q_yaw),
            float(self.ekf_r_xy), float(self.ekf_r_yaw))
        best_effort = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable = QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.cmd_pub = self.create_publisher(Twist, str(self.cmd_vel_topic), 10)
        self.state_pub = self.create_publisher(String, '/auto_dock/state', 10)
        self._last_state_publish_time = 0.0
        self.request_pub = self.create_publisher(Bool, '/auto_dock/request', 10)
        self.odom_qos = best_effort
        self.odom_topic_name = str(self.odom_topic)
        self.odom_subscription = None
        self.create_subscription(
            PoseStamped, str(self.marker_pose_topic), self._marker_cb, best_effort)
        self.create_subscription(
            Bool, str(self.charge_contact_topic), self._contact_cb, reliable)
        self.create_subscription(
            BatteryState, str(self.battery_topic), self._battery_cb, best_effort)
        self.create_subscription(
            String, str(self.alarm_topic), self._alarm_cb, reliable)
        self.create_service(Trigger, '/auto_dock/start', self._start_cb)
        self.create_service(Trigger, '/auto_dock/cancel', self._cancel_cb)
        self.create_service(Trigger, '/auto_dock/leave', self._leave_cb)
        self.create_timer(0.05, self._control_loop)
        self.get_logger().info(
            'Front-camera ArUco docking ready; calibration_confirmed=%s cmd_vel=%s'
            % (str(bool(self.calibration_confirmed)).lower(), self.cmd_vel_topic))

    def _marker_cb(self, msg):
        if self.state not in (DockingState.SEARCH_ARUCO, DockingState.VISUAL_APPROACH):
            return
        if msg.header.frame_id and msg.header.frame_id != str(self.base_frame):
            self.get_logger().warning(
                'Ignoring marker pose in %s; detector must publish base_link'
                % msg.header.frame_id)
            return
        try:
            normal_yaw = marker_normal_yaw(msg.pose.orientation)
        except ValueError:
            return
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        measurement = (msg.pose.position.x, msg.pose.position.y, normal_yaw)
        # 新鲜度按图像采样时间判断，积压帧和重复帧不能延长视觉锁定。
        if (stamp <= self.last_marker_stamp or not 0.0 <= age <= float(self.visual_hold_sec)
                or not all(math.isfinite(v) for v in measurement) or measurement[0] <= 0):
            return
        now = time.monotonic()
        if self.state == DockingState.SEARCH_ARUCO:
            continuous = now - self.last_visual_time <= float(self.visual_hold_sec)
            if self.filter.state is not None:
                continuous &= (
                    math.hypot(measurement[0] - self.filter.state[0],
                               measurement[1] - self.filter.state[1]) <= 0.15 and
                    abs(normalize_angle(measurement[2] - self.filter.state[2])) <= 0.25)
            if not continuous or abs(self.odom_angular) > 0.05:
                self.visual_lock_started = now
                self.visual_lock_samples = 0
                self.filter.reset()
            self.visual_lock_samples += 1
            self._stop()
        self.filter.update(measurement)
        self.last_visual_time = now
        self.last_marker_stamp = stamp
        if self.state == DockingState.SEARCH_ARUCO:
            if (self.visual_lock_samples >= 3 and signal_stable_since(
                    self.visual_lock_started, now, float(self.visual_hold_sec))):
                self._transition(DockingState.VISUAL_APPROACH)

    def _odom_cb(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not -0.05 <= self.get_clock().now().nanoseconds / 1e9 - stamp <= 0.35:
            return
        if not all(math.isfinite(v) for v in (
                msg.pose.pose.position.x, msg.pose.pose.position.y,
                quaternion_yaw(msg.pose.pose.orientation),
                msg.twist.twist.linear.x, msg.twist.twist.angular.z)):
            return
        self.odom_pose = msg.pose.pose
        self.odom_linear = float(msg.twist.twist.linear.x)
        self.odom_angular = float(msg.twist.twist.angular.z)
        self.last_odom_time = time.monotonic()

    def _contact_cb(self, msg):
        self.contact_sources['contact'] = bool(msg.data)
        self._update_charging_state()

    def _battery_cb(self, msg):
        self.contact_sources['battery'] = (
            int(msg.power_supply_status) == BatteryState.POWER_SUPPLY_STATUS_CHARGING)
        self._update_charging_state()
        percentage = float(msg.percentage)
        if not bool(self.auto_start_on_low_battery) or not math.isfinite(percentage):
            return
        if percentage >= float(self.low_battery_threshold) + float(self.low_battery_hysteresis):
            self.low_battery_latched = False
            return
        if percentage > float(self.low_battery_threshold) or self._charging_active():
            return
        now = time.monotonic()
        if (
            not self.low_battery_latched
            or now - self.last_low_battery_request
            >= float(self.low_battery_request_period_sec)
        ):
            request = Bool()
            request.data = True
            self.request_pub.publish(request)
            self.low_battery_latched = True
            self.last_low_battery_request = now

    def _alarm_cb(self, msg):
        try:
            value = int(json.loads(msg.data).get('charge_state', {}).get('value'))
        except (AttributeError, TypeError, ValueError, json.JSONDecodeError):
            return
        if value in (0, 1):
            self.contact_sources['alarm'] = value == 0
            self._update_charging_state()

    def _charging_active(self):
        return any(value is True for value in self.contact_sources.values())

    def _update_charging_state(self):
        now = time.monotonic()
        if self._charging_active():
            if self.charge_active_since is None:
                self.charge_active_since = now
            self.charge_inactive_since = None
        else:
            self.charge_active_since = None
            if self.charge_inactive_since is None:
                self.charge_inactive_since = now

    def _start_cb(self, _request, response):
        if not bool(self.get_parameter('calibration_confirmed').value):
            response.success = False
            response.message = (
                'Refusing motion: set calibration_confirmed=true after measuring '
                'target_marker_x_m and blind_reverse_distance_m')
            return response
        if self._charging_active():
            response.success = False
            response.message = 'Robot is already charging'
            return response
        if self.state not in (DockingState.IDLE, DockingState.FAILED):
            response.success = False
            response.message = 'Docking is already active: %s' % self.state.value
            return response
        self.filter.reset()
        self.last_visual_time = float('-inf')
        self.retry_count = 0
        self.reverse_limit_m = float(self.blind_reverse_distance_m)
        self._transition(DockingState.SEARCH_ARUCO)
        response.success = True
        response.message = 'ArUco docking started'
        return response

    def _cancel_cb(self, _request, response):
        self._stop()
        self._transition(DockingState.IDLE)
        response.success = True
        response.message = 'Docking canceled'
        return response

    def _leave_cb(self, _request, response):
        if self.state != DockingState.CHARGING and not self._charging_active():
            response.success = False
            response.message = 'Robot is not charging'
            return response
        self._transition(DockingState.LEAVE_CHARGER)
        response.success = True
        response.message = 'Leaving charger'
        return response

    def _transition(self, new_state):
        if self.state != new_state:
            self.get_logger().info(
                'Docking state: %s -> %s' % (self.state.value, new_state.value))
        self.state = new_state
        self.state_started = time.monotonic()
        self.aligned_since = None
        self.turn_aligned_since = None
        if new_state == DockingState.SEARCH_ARUCO:
            last_state = None if self.filter.state is None else self.filter.state.copy()
            self.filter.reset()
            self.last_visual_time = float('-inf')
            self.visual_lock_started = None
            self.visual_lock_samples = 0
            self.search_amplitude = float(self.search_initial_amplitude_rad)
            self.search_center_yaw, self.search_direction = search_center_from_marker(
                self._current_yaw(), last_state)
            self.search_switch_time = self.state_started
        if new_state in (
                DockingState.ODOM_APPROACH,
                DockingState.BACK_IN_CONTACT,
                DockingState.RETRY_FORWARD,
                DockingState.LEAVE_CHARGER):
            self.motion_start_xy = self._odom_xy()
        if new_state == DockingState.BACK_IN_CONTACT:
            self.reverse_travel = 0.0
        if new_state == DockingState.ODOM_APPROACH:
            self.odom_approach_last_progress = 0.0
            self.odom_approach_last_progress_time = self.state_started
        self._update_odom_subscription()
        self._publish_state()

    def _update_odom_subscription(self):
        enabled = (
            self.state in self.ACTIVE_STATES
            or self.state == DockingState.LEAVE_CHARGER
        )
        if enabled and self.odom_subscription is None:
            self.odom_subscription = self.create_subscription(
                Odometry, self.odom_topic_name, self._odom_cb, self.odom_qos)
        elif not enabled and self.odom_subscription is not None:
            self.destroy_subscription(self.odom_subscription)
            self.odom_subscription = None
            self.odom_linear = 0.0
            self.odom_angular = 0.0

    def _publish_state(self):
        message = String()
        message.data = self.state.value
        self.state_pub.publish(message)
        self._last_state_publish_time = time.monotonic()

    def _stop(self):
        self.cmd_pub.publish(Twist())

    def _publish_cmd(self, linear=0.0, angular=0.0):
        command = Twist()
        command.linear.x = float(linear)
        command.angular.z = float(angular)
        self.cmd_pub.publish(command)

    def _odom_xy(self):
        if self.odom_pose is None:
            return None
        return (float(self.odom_pose.position.x), float(self.odom_pose.position.y))

    def _distance_from_motion_start(self):
        current = self._odom_xy()
        if self.motion_start_xy is None or current is None:
            return None
        return math.hypot(
            current[0] - self.motion_start_xy[0],
            current[1] - self.motion_start_xy[1])

    def _current_yaw(self):
        if self.odom_pose is None:
            return None
        return quaternion_yaw(self.odom_pose.orientation)

    def _begin_turn(self, state):
        yaw = self._current_yaw()
        if yaw is None:
            self.get_logger().error('Cannot turn for docking without odometry')
            self._transition(DockingState.FAILED)
            return
        if state == DockingState.TURN_TO_DOCK:
            if not self._dock_turn_pose_is_safe():
                self._stop()
                self.get_logger().error('Dock pose is outside the aligned, bounded reverse corridor')
                self._transition(DockingState.FAILED)
                return
            marker_x = 0.0 if self.filter.state is None else float(self.filter.state[0])
            self.reverse_limit_m = reverse_limit_from_marker(
                marker_x, self.target_marker_x_m, self.blind_reverse_distance_m,
                extra_m=self.reverse_contact_extra_m,
                max_m=self.max_reverse_distance_m)
            self.get_logger().info(
                'Will reverse %.3f m after 180 turn (marker_x=%.3f, calibrated=%.3f)'
                % (self.reverse_limit_m, marker_x, float(self.blind_reverse_distance_m)))
        self.turn_target_yaw = normalize_angle(yaw + math.pi)
        self._transition(state)

    def _dock_turn_pose_is_safe(self):
        """桩相对位姿须对准，且转身后的倒车行程不能超过已标定上限。"""
        if self.filter.state is None or not all(math.isfinite(v) for v in self.filter.state):
            return False
        x, y, yaw = self.filter.state
        reverse_needed = (x - float(self.target_marker_x_m) +
                          float(self.blind_reverse_distance_m) + abs(float(self.reverse_contact_extra_m)))
        return (
            float(self.target_marker_x_m) - abs(float(self.turn_x_tol_m)) <= x <=
            float(self.turn_max_marker_x_m) and
            abs(y - float(self.target_marker_y_m)) <= min(
                float(self.turn_y_tol_m), float(self.odom_approach_y_tol_m)) and
            abs(normalize_angle(yaw - float(self.target_normal_yaw_rad))) <=
            float(self.odom_approach_yaw_tol_rad) and
            reverse_needed <= float(self.max_reverse_distance_m))

    def _handle_turn(self, next_state):
        yaw = self._current_yaw()
        if yaw is None:
            self._stop()
            if time.monotonic() - self.state_started > 1.0:
                self._transition(DockingState.FAILED)
            return
        error = normalize_angle(self.turn_target_yaw - yaw)
        if abs(error) > float(self.turn_yaw_tolerance):
            self.turn_aligned_since = None
            angular = max(
                -float(self.turn_max_speed),
                min(float(self.turn_max_speed), 0.7 * error))
            if abs(angular) < float(self.turn_min_speed):
                angular = math.copysign(float(self.turn_min_speed), error)
            self._publish_cmd(angular=angular)
            return
        self._stop()
        now = time.monotonic()
        if self.turn_aligned_since is None:
            self.turn_aligned_since = now
        elif now - self.turn_aligned_since >= float(self.turn_settle_sec):
            self._transition(next_state)

    def _handle_search(self):
        now = time.monotonic()
        if now - self.state_started >= float(self.search_timeout_sec):
            self._stop()
            self.get_logger().error('ArUco search timeout')
            self._transition(DockingState.FAILED)
            return
        if now - self.last_visual_time <= float(self.visual_hold_sec):
            # 重获码后先停车确认，不能在扫掠中凭单帧立即恢复接近。
            self._stop()
            return
        if now - self.state_started < float(self.search_look_ahead_sec):
            self._stop()
            return
        yaw = self._current_yaw()
        if yaw is None or self.search_center_yaw is None:
            if now - self.search_switch_time >= float(self.search_switch_sec):
                self.search_direction *= -1.0
                self.search_switch_time = now
            self._publish_cmd(
                angular=self.search_direction * abs(float(self.search_angular_speed)))
            return
        angular, self.search_direction, self.search_amplitude = expanding_search_step(
            yaw, self.search_center_yaw, self.search_amplitude,
            self.search_direction, self.search_angular_speed,
            self.search_max_amplitude_rad, self.search_amplitude_step_rad)
        self._publish_cmd(angular=angular)

    def _handle_visual_approach(self):
        now = time.monotonic()
        visual_age = now - self.last_visual_time
        if self.filter.state is None:
            self._stop()
            self.get_logger().warning(
                'Visual lock lost with no pose estimate; expanding search')
            self._transition(DockingState.SEARCH_ARUCO)
            return
        marker_x, marker_y, normal_yaw = self.filter.state
        if visual_age > float(self.visual_abort_sec):
            self._stop()
            remaining = odom_approach_distance_if_safe(
                marker_x,
                marker_y - float(self.target_marker_y_m),
                normal_yaw - float(self.target_normal_yaw_rad),
                self.target_marker_x_m,
                self.odom_approach_max_distance_m,
                self.odom_approach_y_tol_m,
                self.odom_approach_yaw_tol_rad)
            current_yaw = self._current_yaw()
            if remaining is not None and current_yaw is not None:
                self.odom_approach_distance = remaining
                self.odom_approach_target_yaw = current_yaw
                self.get_logger().info(
                    'Marker left close camera view after alignment; '
                    'odom approach %.3f m at %.3f m/s'
                    % (remaining, float(self.odom_approach_speed)))
                self._transition(DockingState.ODOM_APPROACH)
                return
            self.get_logger().warning(
                'Visual lock lost for %.2fs; rotating to re-identify marker'
                % visual_age)
            self._transition(DockingState.SEARCH_ARUCO)
            return
        if visual_age > float(self.visual_hold_sec):
            self._stop()
            return

        command = front_approach_command(
            marker_x, marker_y, normal_yaw,
            self.target_marker_x_m, self.target_marker_y_m,
            self.target_normal_yaw_rad,
            self.k_x, self.k_y, self.k_yaw,
            self.min_approach_speed, self.max_forward_speed,
            self.max_approach_reverse_speed, self.max_angular_speed,
            self.drive_bearing_tol_rad, self.drive_yaw_tol_rad,
            self.align_angular_speed, self.yaw_mix_near_m, self.yaw_mix_far_m)
        linear, angular, x_error, y_error, yaw_error = command
        ready = ready_for_blind_turn(
            y_error, self.turn_y_tol_m, marker_x, self.turn_max_marker_x_m,
            self.target_marker_x_m, self.turn_x_tol_m) and self._dock_turn_pose_is_safe()
        if now - self.state_started >= float(self.visual_approach_timeout_sec):
            self._stop()
            self.get_logger().warning(
                'Visual approach timeout (y=%.3f x=%.3f); re-searching ArUco'
                % (y_error, x_error))
            self._transition(DockingState.SEARCH_ARUCO)
            return
        if ready:
            self._stop()
            if self.aligned_since is None:
                self.aligned_since = now
            elif now - self.aligned_since >= float(self.alignment_hold_sec):
                self.get_logger().info(
                    'Visual approach aligned (y=%.3f x=%.3f); turning to reverse into dock'
                    % (y_error, x_error))
                self._begin_turn(DockingState.TURN_TO_DOCK)
            return
        self.aligned_since = None
        yaw_weight = yaw_correction_weight(
            marker_x, self.yaw_mix_near_m, self.yaw_mix_far_m)
        if yaw_weight > 0.5 and abs(yaw_error) > float(self.slow_down_yaw_rad):
            linear *= 0.35
        self._publish_cmd(linear, angular)
        self._log_control(
            'visual x=%.3f y=%.3f yaw=%.3f cmd=(%.3f, %.3f) age=%.3f'
            % (x_error, y_error, yaw_error, linear, angular, visual_age))

    def _handle_odom_approach(self):
        distance = self._distance_from_motion_start()
        now = time.monotonic()
        elapsed = now - self.state_started
        if distance is None or self.odom_approach_target_yaw is None:
            self._stop()
            if elapsed > 1.0:
                self._transition(DockingState.FAILED)
            return
        if distance >= float(self.odom_approach_distance):
            self._stop()
            self.get_logger().info(
                'Odom approach completed: %.3f/%.3f m'
                % (distance, float(self.odom_approach_distance)))
            self._begin_turn(DockingState.TURN_TO_DOCK)
            return
        stall_action = odom_approach_stall_action(
            distance,
            self.odom_approach_last_progress,
            now - self.odom_approach_last_progress_time,
            self.odom_approach_progress_epsilon_m,
            self.odom_approach_stall_sec)
        if stall_action == 'progress':
            self.odom_approach_last_progress = distance
            self.odom_approach_last_progress_time = now
        elif stall_action == 'blocked' and self._dock_turn_pose_is_safe():
            self._stop()
            self.get_logger().info(
                'Odom approach reached front collision stop line at %.3f m; '
                'turning to dock' % distance)
            self._begin_turn(DockingState.TURN_TO_DOCK)
            return
        elif stall_action == 'blocked':
            self._stop()
            self.get_logger().error(
                'Odom approach blocked outside safe docking pose: %.3f m'
                % distance)
            self._transition(DockingState.FAILED)
            return
        timeout = max(
            float(self.odom_approach_timeout_sec),
            float(self.odom_approach_distance) /
            max(0.01, abs(float(self.odom_approach_speed))) + 2.0)
        if elapsed >= timeout:
            self._stop()
            self.get_logger().error(
                'Odom approach timeout: %.3f/%.3f m'
                % (distance, float(self.odom_approach_distance)))
            self._transition(DockingState.FAILED)
            return
        yaw = self._current_yaw()
        yaw_error = normalize_angle(self.odom_approach_target_yaw - yaw)
        angular = max(
            -abs(float(self.yaw_hold_max)),
            min(abs(float(self.yaw_hold_max)),
                float(self.yaw_hold_gain) * yaw_error))
        self._publish_cmd(abs(float(self.odom_approach_speed)), angular)

    def _reverse_timeout_sec(self, speed, minimum):
        travel = max(float(self.reverse_limit_m), 0.05)
        return max(float(minimum), travel / max(0.01, abs(float(speed))) + 2.0)

    def _handle_back_in(self):
        distance = self._distance_from_motion_start()
        elapsed = time.monotonic() - self.state_started
        if distance is None:
            self._stop()
            if elapsed > 1.0:
                self._transition(DockingState.FAILED)
            return
        self.reverse_travel = distance
        creep_start = max(
            0.0,
            float(self.reverse_limit_m) - float(self.contact_creep_distance_m))
        if distance >= creep_start:
            self._transition(DockingState.CONTACT_CREEP)
            return
        if elapsed >= self._reverse_timeout_sec(
                self.blind_reverse_speed, self.blind_reverse_timeout_sec):
            self._begin_retry('back-in timeout')
            return
        self._publish_reverse(float(self.blind_reverse_speed))

    def _handle_contact_creep(self):
        distance = self._distance_from_motion_start()
        if distance is None:
            self._stop()
            self._transition(DockingState.FAILED)
            return
        self.reverse_travel = distance
        if distance >= float(self.reverse_limit_m):
            self._begin_retry('charge contact not detected at reverse limit')
            return
        remaining = max(0.05, float(self.reverse_limit_m) - distance)
        creep_timeout = max(
            float(self.contact_creep_timeout_sec),
            remaining / max(0.01, abs(float(self.contact_creep_speed))) + 1.5)
        if time.monotonic() - self.state_started >= creep_timeout:
            self._begin_retry('contact creep timeout')
            return
        self._publish_reverse(float(self.contact_creep_speed))

    def _publish_reverse(self, speed):
        yaw = self._current_yaw()
        angular = 0.0
        if yaw is not None and self.turn_target_yaw is not None:
            error = normalize_angle(self.turn_target_yaw - yaw)
            angular = max(
                -abs(float(self.yaw_hold_max)),
                min(abs(float(self.yaw_hold_max)), float(self.yaw_hold_gain) * error))
        self._publish_cmd(-abs(float(speed)), angular)

    def _begin_retry(self, reason):
        self._stop()
        if self.retry_count >= int(self.max_retries):
            self.get_logger().error(
                '%s; docking failed after %d retries' % (reason, self.retry_count))
            self._transition(DockingState.FAILED)
            return
        self.retry_count += 1
        extra = max(float(self.retry_clearance_m), 0.05)
        self.reverse_limit_m = min(
            float(self.max_reverse_distance_m),
            float(self.reverse_limit_m) + extra)
        self.get_logger().warning(
            '%s; retry %d/%d, keep reversing to %.3f m (already traveled %.3f m)'
            % (reason, self.retry_count, int(self.max_retries),
               self.reverse_limit_m, self.reverse_travel))
        self._transition(DockingState.CONTACT_CREEP)

    def _handle_retry_forward(self):
        distance = self._distance_from_motion_start()
        if distance is None:
            self._stop()
            self._transition(DockingState.FAILED)
            return
        if distance >= self.retry_target_distance:
            self._stop()
            self._begin_turn(DockingState.TURN_TO_MARKER)
            return
        if time.monotonic() - self.state_started >= float(self.retry_timeout_sec):
            self._stop()
            self._transition(DockingState.FAILED)
            return
        self._publish_cmd(abs(float(self.retry_forward_speed)))

    def _handle_leave(self):
        distance = self._distance_from_motion_start()
        if distance is not None and distance >= float(self.leave_distance):
            self._stop()
            self._transition(DockingState.IDLE)
            return
        if time.monotonic() - self.state_started >= float(self.leave_timeout):
            self._stop()
            self._transition(DockingState.FAILED)
            return
        self._publish_cmd(abs(float(self.leave_speed)))

    def _log_control(self, message):
        now = time.monotonic()
        if now - self._last_control_log >= 1.0:
            self.get_logger().info(message)
            self._last_control_log = now

    def _control_loop(self):
        now = time.monotonic()
        dt = now - self.last_predict_time
        self.last_predict_time = now
        if self.state in self.ACTIVE_STATES and self._charging_active():
            # 首次接触立即停住，稳定确认期间不能继续推向充电桩。
            self._stop()
            if signal_stable_since(self.charge_active_since, now, self.charge_confirm_sec):
                self._transition(DockingState.CHARGING)
            elif now - self._last_state_publish_time >= 0.5:
                self._publish_state()
            return
        elif (
            self.state == DockingState.CHARGING
            and not self._charging_active()
            and signal_stable_since(
                self.charge_inactive_since, now, self.charge_release_sec)
        ):
            self._transition(DockingState.IDLE)

        if self.state in self.ACTIVE_STATES and now - self.last_odom_time > 0.35:
            self._stop()
            if now - self.state_started > 1.0:
                self.get_logger().error('Docking stopped: odometry unavailable or stale')
                self._transition(DockingState.FAILED)
            return
        if self.state in self.ACTIVE_STATES:
            self.filter.predict(self.odom_linear, self.odom_angular, dt)

        if self.state == DockingState.SEARCH_ARUCO:
            self._handle_search()
        elif self.state == DockingState.VISUAL_APPROACH:
            self._handle_visual_approach()
        elif self.state == DockingState.ODOM_APPROACH:
            self._handle_odom_approach()
        elif self.state == DockingState.TURN_TO_DOCK:
            self._handle_turn(DockingState.BACK_IN_CONTACT)
        elif self.state == DockingState.BACK_IN_CONTACT:
            self._handle_back_in()
        elif self.state == DockingState.CONTACT_CREEP:
            self._handle_contact_creep()
        elif self.state == DockingState.RETRY_FORWARD:
            self._handle_retry_forward()
        elif self.state == DockingState.TURN_TO_MARKER:
            self._handle_turn(DockingState.SEARCH_ARUCO)
        elif self.state == DockingState.LEAVE_CHARGER:
            self._handle_leave()

        if now - self._last_state_publish_time >= 0.5:
            self._publish_state()


def main(args=None):
    rclpy.init(args=args)
    node = AutoDockingNode()
    try:
        rclpy.spin(node)
    finally:
        node._stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
