import json
import copy
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist, PolygonStamped, Point32
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from slam_control.motion_safety import external_scan_ranges, forward_scan_is_safe, rotation_scan_is_safe, scan_pose_sweep_is_safe, rotation_sweep_angle, FOOTPRINT_PADDING, ROTATION_PREDICTION_TIME, ROTATION_MIN_PREDICTION_ANGLE
from lifecycle_msgs.srv import GetState
from slam_control.recent_retrace import odometry_sample, retrace_progress, MAX_BACKUP_DISTANCE, BACKUP_SPEED


class RotationSafetyFilter(Node):
    """普通导航维持避障，对桩低速动作按旧流程旁路导航障碍检查。"""

    DOCKING_MOTION_STATES = frozenset({
        'SEARCH_ARUCO', 'VISUAL_APPROACH', 'ODOM_APPROACH', 'TURN_TO_DOCK',
        'BACK_IN_CONTACT', 'CONTACT_CREEP',
    })

    def __init__(self):
        super().__init__('rotation_safety_filter')

        self.declare_parameter('raw_cmd_topic', 'cmd_vel_pre_collision')
        self.declare_parameter('collision_cmd_topic', 'cmd_vel_collision')
        self.declare_parameter('output_cmd_topic', 'cmd_vel')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('docking_bypass_topic', '/docking_collision_bypass')
        self.declare_parameter('use_depth_obstacles', False)
        self.declare_parameter('linear_epsilon', 0.012)
        self.declare_parameter('angular_epsilon', 0.03)
        self.declare_parameter('blocked_linear_epsilon', 0.01)
        self.declare_parameter('collision_cmd_timeout', 0.6)
        self.declare_parameter('scan_timeout', 0.35)
        self.declare_parameter('min_valid_range', 0.05)
        self.declare_parameter('prediction_time', ROTATION_PREDICTION_TIME)
        self.declare_parameter('min_prediction_angle', ROTATION_MIN_PREDICTION_ANGLE)
        self.declare_parameter('angle_step', 0.0872665)
        self.declare_parameter('footprint_padding', FOOTPRINT_PADDING)
        self.declare_parameter('front', 0.37007)
        self.declare_parameter('rear', -0.24223)
        self.declare_parameter('half_width', 0.297805)
        self.declare_parameter('laser_offset_x', 0.29374)
        self.declare_parameter('laser_offset_y', -0.003)
        self.declare_parameter('laser_yaw', 0.0)
        self.declare_parameter('laser_flip_y', True)
        self.declare_parameter('max_released_angular_speed', 0.30)
        self.declare_parameter('log_period_sec', 2.0)

        self.linear_epsilon = float(self.get_parameter('linear_epsilon').value)
        self.angular_epsilon = float(self.get_parameter('angular_epsilon').value)
        self.blocked_linear_epsilon = float(self.get_parameter('blocked_linear_epsilon').value)
        self.collision_cmd_timeout = max(
            0.05, float(self.get_parameter('collision_cmd_timeout').value))
        self.scan_timeout = float(self.get_parameter('scan_timeout').value)
        self.min_valid_range = max(0.0, float(self.get_parameter('min_valid_range').value))
        self.prediction_time = float(self.get_parameter('prediction_time').value)
        self.min_prediction_angle = float(self.get_parameter('min_prediction_angle').value)
        self.angle_step = max(0.02, float(self.get_parameter('angle_step').value))
        self.footprint_padding = max(0.0, float(self.get_parameter('footprint_padding').value))
        self.front = float(self.get_parameter('front').value) + self.footprint_padding
        self.rear = float(self.get_parameter('rear').value) - self.footprint_padding
        self.half_width = float(self.get_parameter('half_width').value) + self.footprint_padding
        self.laser_offset_x = float(self.get_parameter('laser_offset_x').value)
        self.laser_offset_y = float(self.get_parameter('laser_offset_y').value)
        laser_yaw = float(self.get_parameter('laser_yaw').value)
        self.laser_flip_y = bool(self.get_parameter('laser_flip_y').value)
        self.laser_cos_yaw = math.cos(laser_yaw)
        self.laser_sin_yaw = math.sin(laser_yaw)
        self.max_released_angular_speed = abs(float(self.get_parameter('max_released_angular_speed').value))
        self.log_period_sec = float(self.get_parameter('log_period_sec').value)

        self._lock = threading.Lock()
        self._last_raw_cmd = Twist()
        self._last_raw_time = 0.0
        self._last_collision_cmd = None
        self._last_collision_time = 0.0
        self._collision_active_time = float('-inf')
        self._collision_state_future = None
        self._collision_state_requested = 0.0
        self._last_scan = None
        self._last_scan_time = 0.0
        self._last_release_log = 0.0
        self._last_block_log = 0.0
        self._docking_bypass = False
        self._docking_state = 'IDLE'
        self._docking_state_time = 0.0
        self._alarm_values = {key: -1 for key in
                              ('urgent_stop', 'front_collision', 'back_collision')}
        self._last_requested_cmd = Twist()
        self.use_depth_obstacles = bool(self.get_parameter('use_depth_obstacles').value)
        self._depth_status = None
        self._depth_status_time = 0.0
        self._escape_odom = None
        self._escape_owner = 'idle'
        self._escape_owner_time = 0.0
        self._escape_origin = None
        self._escape_started = 0.0

        raw_topic = self.get_parameter('raw_cmd_topic').value
        collision_topic = self.get_parameter('collision_cmd_topic').value
        output_topic = self.get_parameter('output_cmd_topic').value
        scan_topic = self.get_parameter('scan_topic').value
        docking_bypass_topic = self.get_parameter('docking_bypass_topic').value

        self._pub = self.create_publisher(Twist, output_topic, 10)
        self._external_scan_pub = self.create_publisher(
            LaserScan, '/navigation/scan_external', qos_profile_sensor_data)
        self._body_footprint_pub = self.create_publisher(
            PolygonStamped, '/navigation/collision_body_footprint', 1)
        self._status_pub = self.create_publisher(String, '/navigation/motion_safety', 10)
        self._last_status = None
        self._collision_state_client = self.create_client(GetState, '/collision_monitor/get_state')
        self.create_subscription(Twist, raw_topic, self._raw_cmd_cb, 10)
        self.create_subscription(Twist, collision_topic, self._collision_cmd_cb, 10)
        self.create_subscription(LaserScan, scan_topic, self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Bool, docking_bypass_topic, self._docking_bypass_cb, 10)
        self.create_subscription(String, '/auto_dock/state', self._docking_state_cb, 10)
        self.create_subscription(String, '/alarm_state', self._alarm_cb, 10)
        self.create_subscription(String, '/depth_obstacle_filter/status', self._depth_status_cb, 10)
        self.create_subscription(Odometry, '/odom', self._retrace_odom_cb, qos_profile_sensor_data)
        self.create_subscription(String, '/navigation/velocity_owner', self._escape_owner_cb, 10)
        self.create_timer(0.05, self._safety_watchdog)
        self.create_timer(0.2, self._check_collision_liveness)
        self.create_timer(0.2, self._publish_body_footprint)
        self._publish_body_footprint()

        self.get_logger().info(
            'rotation_safety_filter active: raw=%s collision=%s output=%s scan=%s docking_bypass=%s'
            % (raw_topic, collision_topic, output_topic, scan_topic, docking_bypass_topic))

    def _raw_cmd_cb(self, msg):
        now = time.monotonic()
        with self._lock:
            self._last_raw_cmd = msg
            self._last_raw_time = now
            collision_cmd = self._last_collision_cmd
            collision_age = now - self._last_collision_time
            scan = self._last_scan
            scan_age = now - self._last_scan_time
            docking_bypass = self._docking_bypass
            docking_state = self._docking_state

        if docking_bypass and docking_state in self.DOCKING_MOTION_STATES:
            # 对桩期间由旧流程控制接近、转身和接触，不等待碰撞监控持续输出。
            self._process_collision_cmd(msg, Twist(), scan, scan_age, docking_bypass)
            return
        if collision_cmd is not None and collision_age <= self.collision_cmd_timeout:
            return
        if collision_cmd is not None and self._collision_is_available(now):
            self._process_collision_cmd(msg, collision_cmd, scan, scan_age, docking_bypass)
        else:
            self._publish_blocked(msg, 'collision monitor unavailable or stale')

    def _retrace_odom_cb(self, msg):
        with self._lock:
            previous = self._escape_odom
            now = time.monotonic()
            latest = odometry_sample(msg, now, time.time())
            self._escape_odom = latest
            if (previous is None or latest is None or latest[2] != previous[2] or
                    not 0 < now - previous[0] <= 0.5 or
                    math.hypot(latest[1][0] - previous[1][0], latest[1][1] - previous[1][1]) > 0.10):
                self._escape_origin = None

    def _escape_owner_cb(self, msg):
        with self._lock:
            now = time.monotonic()
            if msg.data != self._escape_owner:
                self._escape_origin = None
                sample = self._escape_odom
                if (msg.data == 'escape' and not self._docking_bypass and sample is not None and
                        0 <= now - sample[0] <= 0.35):
                    # 每段后退独立记录起点；不再要求先前直行或离开原地25厘米。
                    self._escape_origin = sample[1]
                    self._escape_started = now
            self._escape_owner, self._escape_owner_time = msg.data, now

    def _escape_requested(self):
        return getattr(self, '_escape_owner', 'idle') == 'escape'

    def _escape_is_safe(self, cmd, now):
        origin = getattr(self, '_escape_origin', None)
        if (not self._escape_requested() or self._docking_bypass or origin is None or
                not 0 <= now - self._escape_owner_time <= 0.35 or
                not 0 <= now - self._escape_started <= 12.0 or
                not 0 <= now - self._last_raw_time <= 0.35 or
                not -BACKUP_SPEED - 1e-6 <= cmd.linear.x < 0 or abs(cmd.linear.y) > 1e-6 or
                abs(cmd.angular.z) > 0.015):
            return False
        # 调用方已持有锁，直接读取深度快照，避免再次获取同一把锁。
        status = self._depth_status if self.use_depth_obstacles else None
        if self.use_depth_obstacles and not (
                status and 0 <= now - self._depth_status_time < 1.5 and
                status.get('healthy') is True and status.get('output_points') == 0):
            return False
        sample = self._escape_odom
        if sample is None or not 0 <= now - sample[0] <= 0.35:
            return False
        progress = retrace_progress((origin, MAX_BACKUP_DISTANCE), sample[1])
        if progress is None or progress >= MAX_BACKUP_DISTANCE:
            return False
        # 受控后退不要求历史走廊或完整后方覆盖；实测障碍仍参与扫掠。
        return scan_pose_sweep_is_safe(
            self._last_scan, [(0, 0, 0), (cmd.linear.x * self.prediction_time, 0, 0)],
            require_observation=False, retrace_only=True, **self._motion_geometry())

    def _check_collision_liveness(self):
        """停车后监控会静默零速；异步查询活性，不能只把静默当作进程死亡。"""
        now = time.monotonic()
        future = self._collision_state_future
        if future is not None:
            if future.done():
                try:
                    response = future.result()
                    self._collision_active_time = (
                        self._collision_state_requested
                        if response is not None and response.current_state.id == 3
                        else float('-inf'))
                except Exception:
                    self._collision_active_time = float('-inf')
                self._collision_state_future = None
            elif now - self._collision_state_requested > self.collision_cmd_timeout:
                self._collision_state_client.remove_pending_request(future)
                self._collision_state_future = None
        if self._collision_state_future is None and self._collision_state_client.service_is_ready():
            try:
                self._collision_state_future = self._collision_state_client.call_async(GetState.Request())
                self._collision_state_requested = now
            except Exception:
                self._collision_active_time = float('-inf')

    def _collision_is_available(self, now):
        command = self._last_collision_cmd
        if command is None:
            return False
        if 0.0 <= now - self._last_collision_time <= self.collision_cmd_timeout:
            return True
        # 只有确认节点仍 active 的旧零速可保留；旧的运动速度绝不延长有效期。
        return (abs(command.linear.x) <= 1e-9 and abs(command.angular.z) <= 1e-9 and
                0.0 <= now - self._collision_active_time <= self.collision_cmd_timeout)

    def _scan_cb(self, msg):
        with self._lock:
            self._last_scan = msg
            self._last_scan_time = time.monotonic()
            self._forward_safety_cache = None
        geometry = self._motion_geometry()
        filtered = copy.copy(msg)
        filtered.ranges = external_scan_ranges(msg, **{key: geometry[key] for key in
            ('body_bounds', 'laser_x', 'laser_y', 'laser_yaw', 'flip_y')})
        self._external_scan_pub.publish(filtered)

    def _publish_body_footprint(self):
        """碰撞时间模型使用实体轮廓，最终扫掠继续保留原有安全边距。"""
        front, rear, width = self._motion_geometry()['body_bounds']
        msg = PolygonStamped()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.polygon.points = [Point32(x=float(x), y=float(y), z=0.0) for x, y in
                              ((front, width), (front, -width), (rear, -width), (rear, width))]
        self._body_footprint_pub.publish(msg)

    def _alarm_cb(self, msg):
        try:
            data = json.loads(msg.data)
            values = {key: data.get(key, {}).get('value') for key in self._alarm_values}
        except (TypeError, ValueError, AttributeError):
            return
        with self._lock:
            for key, value in values.items():
                # 分包中的未知字段不能解除已经触发的防撞或急停。
                if value in (0, 1):
                    self._alarm_values[key] = value
        self._safety_watchdog()

    def _depth_status_cb(self, msg):
        try:
            status = json.loads(msg.data)
            if not isinstance(status, dict):
                status = None
        except (TypeError, ValueError):
            status = None
        with self._lock:
            self._depth_status = status
            self._depth_status_time = time.monotonic()

    def _depth_allows_override(self):
        if not self.use_depth_obstacles:
            return True
        with self._lock:
            status = self._depth_status
            age = time.monotonic() - self._depth_status_time
        # 激光扫掠不能证明深度障碍安全，禁止旋转或对桩旁路覆盖深度停车。
        return bool(status and age < 1.5 and status.get('healthy') is True and
                    status.get('output_points') == 0)

    def _hardware_stop_reason(self, cmd, now):
        if any(value == 0 for value in self._alarm_values.values()):
            return 'bumper or emergency stop active'
        if not all(math.isfinite(v) for v in (cmd.linear.x, cmd.linear.y, cmd.angular.z)):
            return 'nonfinite velocity command'
        if abs(cmd.linear.x) < 1e-6 and abs(cmd.angular.z) < 1e-6:
            return ''
        if self._docking_bypass and self._docking_state in self.DOCKING_MOTION_STATES:
            if not 0.0 <= now - self._docking_state_time <= 0.75:
                return 'docking state stale'
            if not 0.0 <= now - self._last_raw_time <= self.collision_cmd_timeout:
                return 'docking velocity stale'
            if not self._is_docking_bypass_command(cmd):
                return 'docking velocity out of bounds'
            # 仅对桩阶段旁路近障碍；急停和防撞条已在所有出口之前检查。
            return ''
        if (self._last_scan is None or
                not 0.0 <= now - self._last_scan_time <= self.scan_timeout or
                not self._scan_is_usable(self._last_scan)):
            return 'primary scan unavailable or stale'
        if not self._collision_is_available(now):
            return 'collision monitor unavailable or stale'
        if cmd.linear.x < 0.0:
            if self._escape_requested():
                return '' if self._escape_is_safe(cmd, now) else 'backup limit, odometry invalid or obstacle occupied'
            # 普通倒退必须有后方扫掠观测；对桩仍使用上面限定的独立流程。
            self._sweep_diagnostics = {}
            if not scan_pose_sweep_is_safe(
                    self._last_scan, [(0.0, 0.0, 0.0),
                    (cmd.linear.x * self.prediction_time, 0.0, cmd.angular.z * self.prediction_time)],
                    diagnostics=self._sweep_diagnostics, **self._motion_geometry()):
                return 'reverse sweep occupied or unobserved'
        elif cmd.linear.x > 0.0 and not self._forward_sweep_is_safe(cmd):
            return 'forward sweep occupied or unobserved'
        return ''

    def _publish_safe(self, cmd, status_reason='', requested_cmd=None):
        # 所有出口（包括对桩旁路、旋转放行）共用同一个最终停车判断。
        with self._lock:
            self._last_requested_cmd = cmd
            reason = self._hardware_stop_reason(cmd, time.monotonic())
        output = Twist() if reason else cmd
        self._pub.publish(output)
        self._report_motion_safety(reason or status_reason, requested_cmd or cmd, output)
        if reason:
            self._log_throttled('_last_block_log', 'Final motion stop: %s' % reason)

    def _safety_watchdog(self):
        with self._lock:
            reason = self._hardware_stop_reason(self._last_requested_cmd, time.monotonic())
        if reason:
            # 传感器更新或超时立即停车，不等待上游再发速度，也不经过平滑器。
            self._pub.publish(Twist())
            self._report_motion_safety(reason, self._last_requested_cmd, Twist())

    def _report_motion_safety(self, reason, cmd, output=None):
        """仅报告状态变化及低频心跳，不在安全回调中规划或调整定位。"""
        publisher = getattr(self, '_status_pub', None)
        if publisher is None:
            return
        now = time.monotonic()
        blocked = bool(reason)
        state = (blocked, reason)
        if state == self._last_status and now - getattr(self, '_status_time', 0.0) < 0.2:
            return
        self._last_status, self._status_time = state, now
        msg = String()
        output = cmd if output is None else output
        msg.data = json.dumps({'stamp': time.time(), 'blocked': blocked, 'reason': reason,
                               'requested_vx': cmd.linear.x, 'requested_wz': cmd.angular.z,
                               'output_vx': output.linear.x, 'output_wz': output.angular.z,
                               'scan_age_sec': now - self._last_scan_time,
                               'scan_timeout_sec': self.scan_timeout,
                               'collision_age_sec': now - self._last_collision_time,
                               'alarm_values': dict(self._alarm_values),
                               'check': dict(getattr(self, '_sweep_diagnostics', {}))
                               if 'sweep' in reason else {}})
        publisher.publish(msg)

    def _docking_bypass_cb(self, msg):
        with self._lock:
            previous = self._docking_bypass
            self._docking_bypass = bool(msg.data)
        if previous != bool(msg.data):
            self.get_logger().warn('docking_collision_bypass = %s' % str(bool(msg.data)).lower())

    def _docking_state_cb(self, msg):
        with self._lock:
            leaving_contact = (self._docking_state in self.DOCKING_MOTION_STATES
                               and msg.data not in self.DOCKING_MOTION_STATES)
            self._docking_state = msg.data
            self._docking_state_time = time.monotonic()
            if leaving_contact:
                self._last_requested_cmd = Twist()
        if leaving_contact:
            self._pub.publish(Twist())
        self._safety_watchdog()

    def _collision_cmd_cb(self, collision_cmd):
        now = time.monotonic()
        with self._lock:
            self._last_collision_cmd = collision_cmd
            self._last_collision_time = now
            raw_cmd = self._last_raw_cmd
            scan = self._last_scan
            scan_age = now - self._last_scan_time
            docking_bypass = self._docking_bypass

        self._process_collision_cmd(
            raw_cmd, collision_cmd, scan, scan_age, docking_bypass)

    def _process_collision_cmd(
            self, raw_cmd, collision_cmd, scan, scan_age, docking_bypass):
        if docking_bypass and self._is_docking_bypass_command(raw_cmd):
            self._publish_safe(raw_cmd)
            self._log_throttled(
                '_last_release_log',
                'Released raw docking command under docking_collision_bypass: vx=%.3f wz=%.3f'
                % (raw_cmd.linear.x, raw_cmd.angular.z))
            return

        if raw_cmd.linear.x < 0 and self._escape_requested():
            # 前方停车区不能阻止已授权的离障回退，最终出口仍逐次检查限距、障碍和硬件。
            self._publish_safe(raw_cmd)
            return

        rotation_requested = (
            abs(raw_cmd.linear.x) <= self.linear_epsilon and
            abs(raw_cmd.angular.z) >= self.angular_epsilon)
        if rotation_requested:
            if scan is None or scan_age > self.scan_timeout:
                self._publish_blocked(raw_cmd, 'scan unavailable or stale')
                return
            if not self._depth_allows_override():
                self._publish_blocked(raw_cmd, 'depth obstacle active')
                return
            if not self._rotation_sweep_is_safe(scan, raw_cmd.angular.z):
                self._publish_blocked(raw_cmd, 'rotation sweep occupied')
                return

        if not self._should_consider_release(raw_cmd, collision_cmd):
            stopped = (abs(raw_cmd.linear.x) > self.linear_epsilon and
                       abs(collision_cmd.linear.x) <= self.blocked_linear_epsilon)
            # 上报被拦截前的意图，不能把停车后的零速度当成原请求。
            self._publish_safe(collision_cmd, 'collision_stop' if stopped else '', requested_cmd=raw_cmd)
            return

        if not self._depth_allows_override():
            self._publish_safe(collision_cmd)
            return

        if scan is None or scan_age > self.scan_timeout:
            self._publish_blocked(raw_cmd, 'scan unavailable or stale')
            return

        if self._rotation_sweep_is_safe(scan, raw_cmd.angular.z):
            released = Twist()
            released.angular.z = self._clamp(raw_cmd.angular.z, -self.max_released_angular_speed,
                                             self.max_released_angular_speed)
            self._publish_safe(released)
            self._log_throttled(
                '_last_release_log',
                'Released in-place yaw command %.3f rad/s after sweep check' % released.angular.z)
            return

        self._publish_blocked(raw_cmd, 'rotation sweep occupied')

    def _is_docking_bypass_command(self, raw_cmd):
        """旁路仅限状态与命令均新鲜的对桩低速动作。"""
        now = time.monotonic()
        if (self._docking_state not in self.DOCKING_MOTION_STATES or
                not 0.0 <= now - self._docking_state_time <= 0.75 or
                not 0.0 <= now - self._last_raw_time <= self.collision_cmd_timeout or
                not all(math.isfinite(v) for v in (raw_cmd.linear.x, raw_cmd.linear.y, raw_cmd.angular.z)) or
                abs(raw_cmd.linear.y) > 1e-6):
            return False
        vx, wz = raw_cmd.linear.x, abs(raw_cmd.angular.z)
        if self._docking_state in ('SEARCH_ARUCO', 'TURN_TO_DOCK', 'TURN_TO_MARKER'):
            return abs(vx) <= 1e-6 and wz <= 0.28 + 1e-9
        if self._docking_state in ('BACK_IN_CONTACT', 'CONTACT_CREEP'):
            return -0.05 - 1e-9 <= vx <= 0.0 and wz <= 0.08 + 1e-9
        return -0.04 - 1e-9 <= vx <= 0.10 + 1e-9 and wz <= 0.28 + 1e-9

    def _should_consider_release(self, raw_cmd, collision_cmd):
        raw_linear = abs(raw_cmd.linear.x)
        raw_angular = abs(raw_cmd.angular.z)
        if raw_linear > self.linear_epsilon or raw_angular < self.angular_epsilon:
            return False

        collision_linear = abs(collision_cmd.linear.x)
        collision_angular = abs(collision_cmd.angular.z)
        # 纯转向已通过完整扫掠，比例减速也须处理，避免反馈限加速锁在低速。
        angular_was_blocked = collision_angular < raw_angular - 1e-6
        return collision_linear <= self.blocked_linear_epsilon and angular_was_blocked

    def _scan_is_usable(self, scan):
        return (scan is not None and len(scan.ranges) >= 100 and
                math.isfinite(scan.angle_min) and math.isfinite(scan.angle_increment) and
                scan.angle_increment != 0.0 and
                sum(math.isfinite(r) and max(scan.range_min, self.min_valid_range) < r <= scan.range_max
                    for r in scan.ranges) >= 100)

    def _motion_geometry(self):
        return dict(front=self.front, rear=self.rear, half_width=self.half_width,
                    laser_x=self.laser_offset_x, laser_y=self.laser_offset_y,
                    laser_yaw=math.atan2(self.laser_sin_yaw, self.laser_cos_yaw),
                    flip_y=self.laser_flip_y,
                    body_bounds=(self.front - self.footprint_padding,
                                 self.rear + self.footprint_padding,
                                 self.half_width - self.footprint_padding))

    def _forward_sweep_is_safe(self, cmd):
        """按平滑后的实际速度检查前进圆弧，复用同一扫描与命令的结果。"""
        scan = self._last_scan
        key = (id(scan), cmd.linear.x, cmd.angular.z)
        cached = getattr(self, '_forward_safety_cache', None)
        if cached is not None and cached[0] == key:
            self._sweep_diagnostics = cached[2]
            return cached[1]
        diagnostics = {}
        safe = forward_scan_is_safe(
            scan, cmd.linear.x, cmd.angular.z, self.prediction_time,
            diagnostics=diagnostics, **self._motion_geometry())
        self._sweep_diagnostics = diagnostics
        self._forward_safety_cache = (key, safe, diagnostics)
        return safe

    def _rotation_sweep_is_safe(self, scan, angular_z):
        if not self._scan_is_usable(scan):
            self._sweep_diagnostics = {'code': 'scan_unusable'}
            return False
        total_angle = rotation_sweep_angle(angular_z, prediction_time=self.prediction_time,
                                           min_prediction_angle=self.min_prediction_angle)
        # 日常转向恢复发布前的实测障碍策略；主动整圈探测仍单独要求完整观测。
        self._sweep_diagnostics = {}
        return rotation_scan_is_safe(
            scan, total_angle, require_observation=False,
            diagnostics=self._sweep_diagnostics, **self._motion_geometry())

    def _publish_blocked(self, requested_cmd, reason):
        self._publish_safe(Twist(), reason, requested_cmd=requested_cmd)
        self._log_throttled('_last_block_log', 'Kept collision stop for yaw: %s' % reason)

    def _log_throttled(self, attr, text):
        now = time.monotonic()
        last = getattr(self, attr)
        text_attr = attr + '_text'
        previous = getattr(self, text_attr, None)
        if (previous is None or (attr == '_last_block_log' and text != previous) or
                now - last >= max(30.0, self.log_period_sec)):
            setattr(self, attr, now)
            setattr(self, text_attr, text)
            self.get_logger().info(text)

    @staticmethod
    def _clamp(value, low, high):
        return max(low, min(high, value))


def main(args=None):
    rclpy.init(args=args)
    node = RotationSafetyFilter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
