#!/usr/bin/env python3
# auto_docking_node.py - Refactored ROS 2 Humble Version

import rclpy
from rclpy.node import Node
import math
import json
import os
from enum import Enum

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Empty
from rclpy.qos import QoSProfile, ReliabilityPolicy

from slam_control.site_paths import charge_latch_json_path
from slam_control.motion_consistency import (
    directions_disagree,
    signed_longitudinal_displacement,
)
from slam_control.docking_retry import retry_shift_delta

CHARGE_LATCH_FILE = os.environ.get(
    "ROBOT_CHARGE_LATCH_FILE",
    charge_latch_json_path(),
)
MIN_CONTACT_DOCK_DISTANCE = 1.05
DOCK_TIMEOUT_MARGIN_SEC = 10.0

class DockingState(Enum):
    IDLE = "IDLE"
    APPROACHING = "APPROACHING"      # 预想根据深度相机调整机器人位置, 现在跳过该步骤
    ROTATING = "ROTATING"            # 从面向充电桩转到背对充电桩
    DOCKING = "DOCKING"              # 后退, 速度 0.05 m/s
    CHARGING = "CHARGING"
    FAILED = "FAILED"
    LEAVE_CHARGER = "LEAVE_CHARGER"  # 前进三秒, 速度 0.1 m/s
    RETRY_CLEAR = "RETRY_CLEAR"
    RETRY_TURN_OUT = "RETRY_TURN_OUT"
    RETRY_SHIFT = "RETRY_SHIFT"
    RETRY_TURN_BACK = "RETRY_TURN_BACK"

class AutoDockingNode(Node):
    def __init__(self):
        super().__init__('auto_docking_node')
        
        # --- Parameters ---
        self.declare_parameter('dock_distance', 0.75)
        self.declare_parameter('dock_distance_min', MIN_CONTACT_DOCK_DISTANCE)
        self.declare_parameter('leave_speed', 0.1)
        self.declare_parameter('leave_distance', 0.45)
        self.declare_parameter('leave_timeout', 6.0)
        self.declare_parameter('leave_settle_time', 0.5)
        self.declare_parameter('rotate_yaw_tolerance', 0.035)
        self.declare_parameter('rotate_settle_time', 0.3)
        self.declare_parameter('rotate_min_speed', 0.05)
        self.declare_parameter('rotate_max_speed', 0.28)
        self.declare_parameter('dock_speed', 0.04)
        self.declare_parameter('dock_timeout', 25.0)
        self.declare_parameter('dock_timeout_margin', DOCK_TIMEOUT_MARGIN_SEC)
        self.declare_parameter('dock_yaw_hold_gain', 0.35)
        self.declare_parameter('dock_yaw_hold_max', 0.05)
        self.declare_parameter('dock_direction_guard_enabled', True)
        self.declare_parameter('dock_direction_guard_grace_sec', 0.8)
        self.declare_parameter('dock_direction_wrong_way_distance_m', 0.03)
        self.declare_parameter('dock_direction_min_speed_mps', 0.015)
        self.declare_parameter('dock_direction_mismatch_cycles', 3)
        # Non-visual docking retry guard.  The charger has no AprilTag, so the
        # final approach uses a bounded lateral search rather than pretending
        # odometry is an absolute charger-relative sensor.
        self.declare_parameter('dock_slow_after_m', 0.60)
        self.declare_parameter('dock_contact_speed', 0.025)
        self.declare_parameter('dock_edge_yaw_error_rad', 0.070)
        self.declare_parameter('dock_edge_yaw_hold_sec', 0.60)
        self.declare_parameter('dock_edge_min_reverse_m', 0.35)
        self.declare_parameter('dock_back_collision_settle_sec', 0.80)
        self.declare_parameter('dock_max_retries', 4)
        self.declare_parameter('dock_retry_clearance_m', 0.18)
        self.declare_parameter('dock_retry_forward_speed', 0.05)
        self.declare_parameter('dock_retry_lateral_step_m', 0.04)
        self.declare_parameter('dock_retry_max_lateral_offset_m', 0.08)
        self.declare_parameter('dock_retry_shift_speed', 0.04)
        self.declare_parameter('dock_retry_move_timeout_sec', 8.0)
        self.declare_parameter('dock_retry_yaw_tolerance_rad', 0.045)
        self.declare_parameter('dock_retry_yaw_speed_max', 0.16)
        self.declare_parameter('dock_total_timeout_sec', 150.0)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel_pre_collision')
        self.dock_distance = self.get_parameter('dock_distance').value
        self.dock_distance_min = self.get_parameter('dock_distance_min').value
        self.leave_speed = self.get_parameter('leave_speed').value
        self.leave_distance = self.get_parameter('leave_distance').value
        self.leave_timeout = self.get_parameter('leave_timeout').value
        self.leave_settle_time = self.get_parameter('leave_settle_time').value
        self.rotate_yaw_tolerance = self.get_parameter('rotate_yaw_tolerance').value
        self.rotate_settle_time = self.get_parameter('rotate_settle_time').value
        self.rotate_min_speed = self.get_parameter('rotate_min_speed').value
        self.rotate_max_speed = self.get_parameter('rotate_max_speed').value
        self.dock_speed = self.get_parameter('dock_speed').value
        self.dock_timeout = self.get_parameter('dock_timeout').value
        self.dock_timeout_margin = self.get_parameter('dock_timeout_margin').value
        self.dock_yaw_hold_gain = self.get_parameter('dock_yaw_hold_gain').value
        self.dock_yaw_hold_max = self.get_parameter('dock_yaw_hold_max').value
        self.dock_direction_guard_enabled = bool(
            self.get_parameter('dock_direction_guard_enabled').value)
        self.dock_direction_guard_grace_sec = float(
            self.get_parameter('dock_direction_guard_grace_sec').value)
        self.dock_direction_wrong_way_distance_m = float(
            self.get_parameter('dock_direction_wrong_way_distance_m').value)
        self.dock_direction_min_speed_mps = float(
            self.get_parameter('dock_direction_min_speed_mps').value)
        self.dock_direction_mismatch_cycles = max(1, int(
            self.get_parameter('dock_direction_mismatch_cycles').value))
        self.dock_slow_after_m = max(0.0, float(
            self.get_parameter('dock_slow_after_m').value))
        self.dock_contact_speed = max(0.005, float(
            self.get_parameter('dock_contact_speed').value))
        self.dock_edge_yaw_error_rad = max(0.0, float(
            self.get_parameter('dock_edge_yaw_error_rad').value))
        self.dock_edge_yaw_hold_sec = max(0.0, float(
            self.get_parameter('dock_edge_yaw_hold_sec').value))
        self.dock_edge_min_reverse_m = max(0.0, float(
            self.get_parameter('dock_edge_min_reverse_m').value))
        self.dock_back_collision_settle_sec = max(0.0, float(
            self.get_parameter('dock_back_collision_settle_sec').value))
        self.dock_max_retries = max(0, int(
            self.get_parameter('dock_max_retries').value))
        self.dock_retry_clearance_m = max(0.0, float(
            self.get_parameter('dock_retry_clearance_m').value))
        self.dock_retry_forward_speed = max(0.01, float(
            self.get_parameter('dock_retry_forward_speed').value))
        self.dock_retry_lateral_step_m = max(0.0, float(
            self.get_parameter('dock_retry_lateral_step_m').value))
        self.dock_retry_max_lateral_offset_m = max(0.0, float(
            self.get_parameter('dock_retry_max_lateral_offset_m').value))
        self.dock_retry_shift_speed = max(0.01, float(
            self.get_parameter('dock_retry_shift_speed').value))
        self.dock_retry_move_timeout_sec = max(1.0, float(
            self.get_parameter('dock_retry_move_timeout_sec').value))
        self.dock_retry_yaw_tolerance_rad = max(0.01, float(
            self.get_parameter('dock_retry_yaw_tolerance_rad').value))
        self.dock_retry_yaw_speed_max = max(0.03, float(
            self.get_parameter('dock_retry_yaw_speed_max').value))
        self.dock_total_timeout_sec = max(10.0, float(
            self.get_parameter('dock_total_timeout_sec').value))
        
        # --- State Variables ---
        self.state = DockingState.IDLE
        self.robot_pose = None
        self.target_yaw = 0.0
        # Only the live charge signal represents CHARGING. The persisted latch is
        # kept for compatibility with older deployments, but it must not make an
        # idle robot look like it is currently charging.
        self.is_connected = False
        # Set after a confirmed leave motion; blocks stale dock latch from
        # re-entering CHARGING while the robot is away from the charger.
        self.departure_confirmed = False
        self.charge_contact_active = None
        self.charge_state_value = None
        self.back_collision_active = None
        self.state_start_time = self.get_clock().now()
        self.leave_start_xy = None
        self.leave_stop_time = None
        self.dock_start_xy = None
        self.dock_start_yaw = None
        self.robot_linear_x = None
        self.dock_direction_mismatch_count = 0
        self.docking_attempt_id = 0
        self.rotate_aligned_since = None
        self.docking_workflow_start_time = None
        self.dock_retry_count = 0
        self.dock_retry_lane_offset_m = 0.0
        self.dock_retry_shift_delta_m = 0.0
        self.dock_retry_target_lane_m = 0.0
        self.retry_motion_start_xy = None
        self.retry_motion_start_yaw = None
        self.retry_turn_target_yaw = None
        self.dock_edge_yaw_since = None
        self.dock_back_collision_since = None
        self.dock_fault_reason = ''
        
        # --- ROS Setup ---
        qos_best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        qos_reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        
        # Pub/Sub
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.cmd_vel_pub = self.create_publisher(Twist, cmd_vel_topic, 10)
        # Keep the legacy scalar state topic for compatibility.  status_v2
        # adds an attempt id so clients can never confuse a previous FAILED or
        # CHARGING state with the newly requested docking attempt.
        self.status_pub = self.create_publisher(String, '/docking/status', 10)
        self.status_v2_pub = self.create_publisher(String, '/docking/status_v2', 10)
        
        # Use EKF odometry so dock departure distance and heading stay stable.
        self.create_subscription(Odometry, '/odom', self._odom_cb, qos_best_effort)
        self.create_subscription(String, '/alarm_state', self._alarm_cb, qos_reliable)
        
        # Services
        self.create_service(Empty, '/start_docking', self._start_srv_cb)
        self.create_service(Empty, '/start_docking_aligned', self._start_aligned_srv_cb)
        self.create_service(Empty, '/leave_charger', self._leave_srv_cb)
        
        # Main Loop (10Hz)
        self.create_timer(0.1, self._control_loop)
        self.get_logger().info(
            f"Auto Docking Node Refactored & Ready. charge_connected_latch={self.is_connected}, "
            f"dock_distance={self._effective_dock_distance():.2f}m, "
            f"dock_timeout={self._effective_dock_timeout():.1f}s")

    # --- Callbacks ---

    def _odom_cb(self, msg):
        self.robot_pose = msg.pose.pose
        self.robot_linear_x = float(msg.twist.twist.linear.x)

    def _load_charge_latch(self):
        try:
            with open(CHARGE_LATCH_FILE, "r", encoding="utf-8") as f:
                data = json.load(f)
            return bool(data.get("connected", False))
        except FileNotFoundError:
            return False
        except Exception as e:
            self.get_logger().warn(f"Failed to load charge latch: {e}")
            return False

    def _save_charge_latch(self):
        try:
            os.makedirs(os.path.dirname(CHARGE_LATCH_FILE), exist_ok=True)
            with open(CHARGE_LATCH_FILE, "w", encoding="utf-8") as f:
                json.dump({"connected": bool(self.is_connected)}, f)
        except Exception as e:
            self.get_logger().warn(f"Failed to save charge latch: {e}")

    def _alarm_cb(self, msg):
        """Track charge and rear-collision signals independently.

        robot_control_node may publish one alarm register at a time while the
        other fields are -1.  Never return early just because charge_state is
        unavailable, otherwise a valid back_collision sample is lost.
        """
        try:
            data = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError, ValueError):
            self.get_logger().error("Failed to parse alarm_state JSON")
            return

        try:
            charge_raw = int(data.get("charge_state", {}).get("value", -1))
        except (TypeError, ValueError):
            charge_raw = -1
        if charge_raw in (0, 1):
            self.charge_state_value = charge_raw
            self.charge_contact_active = (charge_raw == 0)
            if self.charge_contact_active and not self.is_connected:
                self.is_connected = True
                self._save_charge_latch()
                self.get_logger().info(
                    f"Charge contact detected: value={charge_raw}, dock_latched={self.is_connected}")
            if self.charge_contact_active and self.state in (
                    DockingState.DOCKING, DockingState.RETRY_CLEAR,
                    DockingState.RETRY_TURN_OUT, DockingState.RETRY_SHIFT,
                    DockingState.RETRY_TURN_BACK):
                self.get_logger().info(
                    "Charge contact event confirmed for current docking workflow.")
                self._stop_robot()
                self._transition_to(DockingState.CHARGING)
            elif not self.charge_contact_active and self.is_connected:
                self.is_connected = False
                self._save_charge_latch()
                self.get_logger().info(
                    f"Charge contact inactive: value={charge_raw}, dock_latched={self.is_connected}")
                if self.state == DockingState.CHARGING:
                    self._transition_to(DockingState.IDLE)
        elif charge_raw != -1:
            self.get_logger().warn(
                f"Ignoring unknown charge_state value: {charge_raw}")

        try:
            back_raw = int(data.get("back_collision", {}).get("value", -1))
        except (TypeError, ValueError):
            back_raw = -1
        if back_raw in (0, 1):
            # The alarm convention is active-low, matching urgent-stop and
            # charge_state in robot_control_node.
            self.back_collision_active = (back_raw == 0)
        elif back_raw != -1:
            self.get_logger().warn(
                f"Ignoring unknown back_collision value: {back_raw}")

    def _begin_docking_attempt(self):
        """Allocate one externally visible workflow id and reset local retries."""
        self.docking_attempt_id = int(getattr(self, 'docking_attempt_id', 0)) + 1
        self.dock_direction_mismatch_count = 0
        self.dock_retry_count = 0
        self.dock_retry_lane_offset_m = 0.0
        self.dock_retry_shift_delta_m = 0.0
        self.dock_retry_target_lane_m = 0.0
        self.dock_edge_yaw_since = None
        self.dock_back_collision_since = None
        self.dock_fault_reason = ''
        get_clock = getattr(self, 'get_clock', None)
        self.docking_workflow_start_time = (
            get_clock().now() if callable(get_clock) else None)
        return self.docking_attempt_id

    def _publish_status(self):
        """Publish backward-compatible state plus attempt-correlated status."""
        state = self.state.value
        legacy = String()
        legacy.data = state
        self.status_pub.publish(legacy)

        status_v2 = String()
        status_v2.data = json.dumps({
            'version': 2,
            'attempt_id': int(getattr(self, 'docking_attempt_id', 0)),
            'state': state,
            'retry_count': int(getattr(self, 'dock_retry_count', 0)),
            'retry_lane_offset_m': round(float(getattr(
                self, 'dock_retry_lane_offset_m', 0.0)), 4),
            'fault_reason': str(getattr(self, 'dock_fault_reason', '')),
        }, separators=(',', ':'))
        self.status_v2_pub.publish(status_v2)

    def _start_srv_cb(self, request, response):
        if self.state in (DockingState.IDLE, DockingState.FAILED):
            self._begin_docking_attempt()
            self._transition_to(DockingState.APPROACHING)
        else:
            self.get_logger().warn(f"Ignoring start_docking while state={self.state.value}")
        return response

    def _start_aligned_srv_cb(self, request, response):
        if self.state in (DockingState.IDLE, DockingState.FAILED, DockingState.CHARGING):
            if self.state == DockingState.CHARGING:
                self.get_logger().warn(
                    "Starting a new aligned docking attempt; clearing stale charging state.")
                self.is_connected = False
                self.charge_contact_active = False
                self.charge_state_value = None
                self._save_charge_latch()
            self._begin_docking_attempt()
            self.get_logger().info(
                f"Starting docking attempt={self.docking_attempt_id} from externally aligned back-in yaw.")
            if self.robot_pose is not None:
                self.target_yaw = self._get_yaw(self.robot_pose.orientation)
            self._transition_to(DockingState.DOCKING)
        else:
            self.get_logger().warn(f"Ignoring start_docking_aligned while state={self.state.value}")
        return response

    def _leave_srv_cb(self, request, response):
        if self.state == DockingState.CHARGING or self.is_connected:
            self._transition_to(DockingState.LEAVE_CHARGER)
        return response

    # --- Logic Helpers ---

    def _transition_to(self, new_state):
        self.get_logger().info(f"Transitioning: {self.state.value} -> {new_state.value}")
        self.state = new_state
        self.state_start_time = self.get_clock().now()
        if new_state == DockingState.ROTATING:
            self.rotate_aligned_since = None
        elif new_state != DockingState.ROTATING:
            self.rotate_aligned_since = None
        if new_state == DockingState.CHARGING:
            self.departure_confirmed = False
            self.dock_fault_reason = ''
        if new_state == DockingState.FAILED:
            self._stop_robot()
        if new_state == DockingState.LEAVE_CHARGER and self.robot_pose is not None:
            self.leave_start_xy = (
                self.robot_pose.position.x,
                self.robot_pose.position.y
            )
            self.leave_stop_time = None
        elif new_state == DockingState.DOCKING and self.robot_pose is not None:
            self.dock_start_xy = (
                self.robot_pose.position.x,
                self.robot_pose.position.y
            )
            self.dock_start_yaw = self._get_yaw(self.robot_pose.orientation)
            self.dock_direction_mismatch_count = 0
        elif new_state != DockingState.LEAVE_CHARGER:
            self.leave_start_xy = None
            self.leave_stop_time = None
        if new_state not in (
                DockingState.DOCKING, DockingState.RETRY_CLEAR,
                DockingState.RETRY_TURN_OUT, DockingState.RETRY_SHIFT,
                DockingState.RETRY_TURN_BACK):
            self.dock_start_xy = None
            self.dock_start_yaw = None
            self.dock_direction_mismatch_count = 0

    def _stop_robot(self):
        self.get_logger().info(f"cmd: 0 0 0")
        self.cmd_vel_pub.publish(Twist())

    def _get_yaw(self, q):
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def _clamp(self, value, low, high):
        return max(low, min(high, value))

    def _docking_yaw_hold_angular(self, current_yaw):
        yaw_err = self._normalize_angle(self.target_yaw - current_yaw)
        angular = float(self.dock_yaw_hold_gain) * yaw_err
        limit = abs(float(self.dock_yaw_hold_max))
        return self._clamp(angular, -limit, limit)

    def _effective_dock_distance(self):
        configured_distance = max(0.0, float(self.dock_distance))
        contact_floor = max(0.0, float(self.dock_distance_min))
        return max(configured_distance, contact_floor)

    def _effective_dock_timeout(self):
        configured_timeout = max(0.0, float(self.dock_timeout))
        speed = max(0.01, abs(float(self.dock_speed)))
        margin = max(0.0, float(self.dock_timeout_margin))
        distance_timeout = self._effective_dock_distance() / speed + margin
        return max(configured_timeout, distance_timeout)

    def _workflow_elapsed(self):
        start = getattr(self, 'docking_workflow_start_time', None)
        if start is None:
            return 0.0
        return (self.get_clock().now() - start).nanoseconds / 1e9

    def _fail_docking_workflow(self, reason):
        self.dock_fault_reason = str(reason)
        self.get_logger().error(
            f"DOCKING_WORKFLOW_FAILED attempt={int(getattr(self, 'docking_attempt_id', 0))} "
            f"retries={int(getattr(self, 'dock_retry_count', 0))}/"
            f"{int(getattr(self, 'dock_max_retries', 0))} "
            f"reason={self.dock_fault_reason}")
        self._stop_robot()
        self._transition_to(DockingState.FAILED)

    def _request_retry(self, reason):
        """Stop the current reverse and move to a bounded neighboring lane."""
        self._stop_robot()
        self.dock_fault_reason = str(reason)
        if self.is_connected or self.charge_contact_active:
            self._transition_to(DockingState.CHARGING)
            return True
        if self._workflow_elapsed() >= float(getattr(
                self, 'dock_total_timeout_sec', 150.0)):
            self._fail_docking_workflow(
                f"total_timeout_after_{reason}")
            return False
        if self.dock_retry_count >= self.dock_max_retries:
            self._fail_docking_workflow(
                f"retry_exhausted_after_{reason}")
            return False
        if self.robot_pose is None:
            self._fail_docking_workflow(
                f"odom_unavailable_for_retry_after_{reason}")
            return False

        self.dock_retry_count += 1
        shift_delta, lane_target = retry_shift_delta(
            self.dock_retry_lane_offset_m, self.dock_retry_count,
            self.dock_retry_lateral_step_m,
            self.dock_retry_max_lateral_offset_m)
        self.dock_retry_shift_delta_m = float(shift_delta)
        self.dock_retry_target_lane_m = float(lane_target)
        self.retry_motion_start_xy = (
            self.robot_pose.position.x, self.robot_pose.position.y)
        self.retry_motion_start_yaw = self._get_yaw(self.robot_pose.orientation)
        self.retry_turn_target_yaw = None
        self.dock_edge_yaw_since = None
        self.dock_back_collision_since = None
        self.back_collision_active = None
        self.get_logger().warn(
            "DOCKING_RETRY_START "
            f"retry={self.dock_retry_count}/{self.dock_max_retries} "
            f"reason={reason} "
            f"lane_current={self.dock_retry_lane_offset_m:.3f}m "
            f"lane_target={lane_target:.3f}m "
            f"shift_delta={shift_delta:.3f}m")
        self._transition_to(DockingState.RETRY_CLEAR)
        return True

    def _signed_motion_from(self, start_xy, start_yaw):
        if start_xy is None or self.robot_pose is None:
            return 0.0
        return signed_longitudinal_displacement(
            start_xy[0], start_xy[1], start_yaw,
            self.robot_pose.position.x, self.robot_pose.position.y)

    def _retry_turn_step(self, target_yaw):
        if self.robot_pose is None:
            self._stop_robot()
            return False
        current_yaw = self._get_yaw(self.robot_pose.orientation)
        error = self._normalize_angle(target_yaw - current_yaw)
        if abs(error) <= self.dock_retry_yaw_tolerance_rad:
            self._stop_robot()
            return True
        cmd = Twist()
        angular = self._clamp(0.8 * error,
                              -self.dock_retry_yaw_speed_max,
                              self.dock_retry_yaw_speed_max)
        if abs(angular) < 0.035:
            angular = math.copysign(0.035, error)
        cmd.angular.z = angular
        self.cmd_vel_pub.publish(cmd)
        return False

    def _handle_retry_clear(self):
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        if elapsed > self.dock_retry_move_timeout_sec:
            self._fail_docking_workflow('retry_clear_timeout')
            return
        progress = self._signed_motion_from(
            self.retry_motion_start_xy, self.retry_motion_start_yaw)
        if progress >= self.dock_retry_clearance_m:
            self._stop_robot()
            direction = 1.0 if self.dock_retry_shift_delta_m >= 0.0 else -1.0
            self.retry_turn_target_yaw = self._normalize_angle(
                self.target_yaw + direction * math.pi / 2.0)
            self._transition_to(DockingState.RETRY_TURN_OUT)
            return
        cmd = Twist()
        cmd.linear.x = abs(self.dock_retry_forward_speed)
        if self.robot_pose is not None:
            # Clear the charger along the heading at which contact occurred.
            # Do not try to rotate back to target_yaw while the chassis may
            # still be rubbing an edge.
            current_yaw = self._get_yaw(self.robot_pose.orientation)
            clear_yaw_error = self._normalize_angle(
                self.retry_motion_start_yaw - current_yaw)
            cmd.angular.z = self._clamp(0.4 * clear_yaw_error, -0.03, 0.03)
        self.cmd_vel_pub.publish(cmd)

    def _handle_retry_turn_out(self):
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        if elapsed > self.dock_retry_move_timeout_sec:
            self._fail_docking_workflow('retry_turn_out_timeout')
            return
        if not self._retry_turn_step(self.retry_turn_target_yaw):
            return
        if self.robot_pose is None:
            self._fail_docking_workflow('retry_shift_odom_unavailable')
            return
        self.retry_motion_start_xy = (
            self.robot_pose.position.x, self.robot_pose.position.y)
        self.retry_motion_start_yaw = self.retry_turn_target_yaw
        self._transition_to(DockingState.RETRY_SHIFT)

    def _handle_retry_shift(self):
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        if elapsed > self.dock_retry_move_timeout_sec:
            self._fail_docking_workflow('retry_shift_timeout')
            return
        target_distance = abs(self.dock_retry_shift_delta_m)
        progress = self._signed_motion_from(
            self.retry_motion_start_xy, self.retry_motion_start_yaw)
        if progress >= target_distance:
            self._stop_robot()
            self.dock_retry_lane_offset_m = self.dock_retry_target_lane_m
            self.retry_turn_target_yaw = float(self.target_yaw)
            self._transition_to(DockingState.RETRY_TURN_BACK)
            return
        cmd = Twist()
        cmd.linear.x = abs(self.dock_retry_shift_speed)
        if self.robot_pose is not None:
            current_yaw = self._get_yaw(self.robot_pose.orientation)
            yaw_error = self._normalize_angle(
                self.retry_motion_start_yaw - current_yaw)
            cmd.angular.z = self._clamp(0.5 * yaw_error, -0.05, 0.05)
        self.cmd_vel_pub.publish(cmd)

    def _handle_retry_turn_back(self):
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        if elapsed > self.dock_retry_move_timeout_sec:
            self._fail_docking_workflow('retry_turn_back_timeout')
            return
        if not self._retry_turn_step(self.target_yaw):
            return
        self.get_logger().info(
            "DOCKING_RETRY_READY "
            f"retry={self.dock_retry_count} "
            f"lane_offset={self.dock_retry_lane_offset_m:.3f}m; "
            "starting a fresh short reverse attempt")
        self.dock_fault_reason = ''
        self.dock_edge_yaw_since = None
        self.dock_back_collision_since = None
        self._transition_to(DockingState.DOCKING)

    # --- State Behaviors ---

    def _handle_approaching(self):
        if not self.robot_pose:
            self._stop_robot()
            return
        current_yaw = self._get_yaw(self.robot_pose.orientation)
        self.target_yaw = self._normalize_angle(current_yaw - math.pi)
        self._transition_to(DockingState.ROTATING)

    def _handle_rotating(self):
        if not self.robot_pose:
            self._stop_robot()
            return
        current_yaw = self._get_yaw(self.robot_pose.orientation)
        err = self._normalize_angle(self.target_yaw - current_yaw)

        if abs(err) > self.rotate_yaw_tolerance:
            self.rotate_aligned_since = None
            cmd = Twist()
            angular = 0.6 * err
            angular = max(-self.rotate_max_speed, min(self.rotate_max_speed, angular))
            if abs(angular) < self.rotate_min_speed:
                angular = math.copysign(self.rotate_min_speed, err)
            cmd.angular.z = angular
            self.cmd_vel_pub.publish(cmd)
            self.get_logger().info(f"cmd: {cmd.linear.x:.2f} {cmd.angular.z:.2f}, current_yaw: {current_yaw:.2f}, target_yaw: {self.target_yaw:.2f}")
        else:
            self._stop_robot()
            now = self.get_clock().now()
            if self.rotate_aligned_since is None:
                self.rotate_aligned_since = now
                self.get_logger().info(
                    f"Rotate aligned; settling for {self.rotate_settle_time:.2f}s before docking")
                return
            settle_elapsed = (now - self.rotate_aligned_since).nanoseconds / 1e9
            if settle_elapsed >= self.rotate_settle_time:
                self._transition_to(DockingState.DOCKING)

    def _handle_docking(self):
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        dock_distance_limit = self._effective_dock_distance()
        dock_timeout_limit = self._effective_dock_timeout()

        if self._workflow_elapsed() >= float(getattr(
                self, 'dock_total_timeout_sec', 150.0)):
            self._fail_docking_workflow('total_workflow_timeout')
            return

        if self.dock_start_xy is None or self.dock_start_yaw is None:
            if self.robot_pose is not None:
                self.dock_start_xy = (
                    self.robot_pose.position.x,
                    self.robot_pose.position.y
                )
                self.dock_start_yaw = self._get_yaw(self.robot_pose.orientation)
            elif elapsed > 1.0:
                self._fail_docking_workflow(
                    'odom_pose_unavailable_refusing_blind_reverse')
                return
            else:
                self._stop_robot()
                return

        signed_forward = 0.0
        reverse_distance = 0.0
        current_yaw = None
        yaw_error = 0.0
        if self.robot_pose is not None:
            signed_forward = signed_longitudinal_displacement(
                self.dock_start_xy[0], self.dock_start_xy[1],
                self.dock_start_yaw,
                self.robot_pose.position.x, self.robot_pose.position.y)
            reverse_distance = max(0.0, -signed_forward)
            current_yaw = self._get_yaw(self.robot_pose.orientation)
            yaw_error = self._normalize_angle(self.target_yaw - current_yaw)

        # Rear bumper/collision is independent evidence that blind reverse must
        # stop.  Give the charge input a short window to arrive; if it does not,
        # clear the charger and search a neighboring lane rather than spinning.
        if bool(getattr(self, 'back_collision_active', False)) and not self.is_connected:
            now = self.get_clock().now()
            if self.dock_back_collision_since is None:
                self.dock_back_collision_since = now
                self.get_logger().warn(
                    'DOCK_EDGE_CONTACT rear collision detected without charge; '
                    'stopping while waiting for charge confirmation')
            self._stop_robot()
            held = (now - self.dock_back_collision_since).nanoseconds / 1e9
            if held >= float(getattr(
                    self, 'dock_back_collision_settle_sec', 0.80)):
                self._request_retry('rear_collision_without_charge')
            return
        self.dock_back_collision_since = None

        # A growing yaw error near the charger is a strong practical symptom of
        # one-sided edge contact.  Do not let yaw-hold keep twisting the chassis
        # while wheel odometry falsely accumulates reverse distance.
        edge_min_reverse = float(getattr(self, 'dock_edge_min_reverse_m', 0.35))
        edge_yaw_error = float(getattr(self, 'dock_edge_yaw_error_rad', 0.070))
        edge_yaw_hold = float(getattr(self, 'dock_edge_yaw_hold_sec', 0.60))
        if (reverse_distance >= edge_min_reverse and
                abs(yaw_error) >= edge_yaw_error):
            now = self.get_clock().now()
            if self.dock_edge_yaw_since is None:
                self.dock_edge_yaw_since = now
            held = (now - self.dock_edge_yaw_since).nanoseconds / 1e9
            if held >= edge_yaw_hold:
                self.get_logger().warn(
                    'DOCK_EDGE_CONTACT yaw divergence persisted: '
                    f'error={yaw_error:.3f}rad reverse={reverse_distance:.3f}m; '
                    'stopping before wheel-spin corrupts odometry')
                self._request_retry('persistent_yaw_divergence')
                return
        else:
            self.dock_edge_yaw_since = None

        # Safety rule: docking commands reverse motion. If fused odometry says
        # the robot persistently moves forward, this is not a charger miss but a
        # motion-estimation fault; retries would only compound it.
        guard_enabled = bool(getattr(self, 'dock_direction_guard_enabled', True))
        grace = max(0.0, float(getattr(
            self, 'dock_direction_guard_grace_sec', 0.8)))
        wrong_way_limit = max(0.0, float(getattr(
            self, 'dock_direction_wrong_way_distance_m', 0.03)))
        min_speed = max(0.0, float(getattr(
            self, 'dock_direction_min_speed_mps', 0.015)))
        mismatch_limit = max(1, int(getattr(
            self, 'dock_direction_mismatch_cycles', 3)))
        measured_vx = getattr(self, 'robot_linear_x', None)

        if guard_enabled and elapsed >= grace:
            speed_mismatch = (
                measured_vx is not None and
                directions_disagree(-abs(float(self.dock_speed)), measured_vx,
                                    min_speed, min_speed))
            if speed_mismatch:
                self.dock_direction_mismatch_count = int(getattr(
                    self, 'dock_direction_mismatch_count', 0)) + 1
            else:
                self.dock_direction_mismatch_count = 0

            wrong_way_pose = signed_forward >= wrong_way_limit > 0.0
            if wrong_way_pose or self.dock_direction_mismatch_count >= mismatch_limit:
                reason = (
                    'odom_direction_mismatch '
                    f'command_vx={-abs(float(self.dock_speed)):.3f} '
                    f'odom_vx={"unavailable" if measured_vx is None else f"{measured_vx:.3f}"} '
                    f'signed_forward={signed_forward:.3f}')
                self.get_logger().error(
                    'ODOM_DIRECTION_MISMATCH during docking: ' + reason)
                self._fail_docking_workflow(reason)
                return

        if reverse_distance >= dock_distance_limit:
            self.get_logger().warn(
                f"Dock reverse distance reached without charge connection: "
                f"{reverse_distance:.2f} m >= {dock_distance_limit:.2f} m")
            self._request_retry('reverse_limit_without_charge')
            return
        if elapsed > dock_timeout_limit:
            self.get_logger().warn(
                f"Docking timeout reached: {elapsed:.1f}s >= {dock_timeout_limit:.1f}s")
            self._request_retry('reverse_timeout_without_charge')
            return

        cmd = Twist()
        command_speed = abs(float(self.dock_speed))
        if reverse_distance >= float(getattr(self, 'dock_slow_after_m', 0.60)):
            command_speed = min(command_speed, abs(float(getattr(
                self, 'dock_contact_speed', 0.025))))
        cmd.linear.x = -command_speed
        if current_yaw is not None:
            cmd.angular.z = self._docking_yaw_hold_angular(current_yaw)
        self.cmd_vel_pub.publish(cmd)
        self.get_logger().info(
            f"cmd: {cmd.linear.x:.3f} {cmd.angular.z:.3f}, "
            f"dock_reverse_dist: {reverse_distance:.2f}/{dock_distance_limit:.2f}, "
            f"signed_forward: {signed_forward:.2f}, yaw_error: {yaw_error:.3f}, "
            f"odom_vx: {'n/a' if measured_vx is None else f'{measured_vx:.3f}'}, "
            f"retry: {self.dock_retry_count}/{self.dock_max_retries}, "
            f"lane: {self.dock_retry_lane_offset_m:.3f}m, "
            f"dock_time: {elapsed:.1f}/{dock_timeout_limit:.1f}s")

    def _handle_leaving(self):
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9
        if self.leave_stop_time is not None:
            settle_elapsed = (self.get_clock().now() - self.leave_stop_time).nanoseconds / 1e9
            if settle_elapsed >= self.leave_settle_time:
                self._transition_to(DockingState.IDLE)
            else:
                self._stop_robot()
            return

        distance_moved = 0.0
        if self.leave_start_xy is not None and self.robot_pose is not None:
            dx = self.robot_pose.position.x - self.leave_start_xy[0]
            dy = self.robot_pose.position.y - self.leave_start_xy[1]
            distance_moved = math.hypot(dx, dy)

        if distance_moved >= self.leave_distance:
            self.get_logger().info(
                f"Leave charger distance reached: {distance_moved:.2f} m >= {self.leave_distance:.2f} m")
            if self.is_connected:
                self.is_connected = False
                self._save_charge_latch()
                self.get_logger().info("Leave distance confirmed; dock latch cleared.")
            self.departure_confirmed = True
            self._stop_robot()
            self.leave_stop_time = self.get_clock().now()
            return

        if elapsed >= self.leave_timeout:
            self.get_logger().error(
                f"Leave charger failed: timeout reached at {distance_moved:.2f} m "
                f"< {self.leave_distance:.2f} m; keeping dock latch and blocking navigation.")
            self._stop_robot()
            self._transition_to(DockingState.CHARGING)
            return

        cmd = Twist()
        cmd.linear.x = self.leave_speed
        self.cmd_vel_pub.publish(cmd)
        self.get_logger().info(
            f"cmd: {cmd.linear.x:.2f} {cmd.angular.z:.2f}, leave_dist: {distance_moved:.2f}/{self.leave_distance:.2f}")

    # --- Main Loop ---

    def _control_loop(self):
        try:
            if self.state == DockingState.APPROACHING:
                self._handle_approaching()
            elif self.state == DockingState.ROTATING:
                self._handle_rotating()
            elif self.state == DockingState.DOCKING:
                self._handle_docking()
            elif self.state == DockingState.RETRY_CLEAR:
                self._handle_retry_clear()
            elif self.state == DockingState.RETRY_TURN_OUT:
                self._handle_retry_turn_out()
            elif self.state == DockingState.RETRY_SHIFT:
                self._handle_retry_shift()
            elif self.state == DockingState.RETRY_TURN_BACK:
                self._handle_retry_turn_back()
            elif self.state == DockingState.LEAVE_CHARGER:
                self._handle_leaving()
            elif self.state in (DockingState.IDLE, DockingState.FAILED):
                if self.is_connected:
                    self._transition_to(DockingState.CHARGING)
            elif self.state == DockingState.CHARGING:
                if not self.is_connected:
                    self._transition_to(DockingState.IDLE)
            # Status update is attempt-correlated in v2 while preserving the
            # legacy scalar topic for existing tools.
            self._publish_status()
            
        except Exception as e:
            self.get_logger().error(f"Loop error: {e}")
            self._stop_robot()
            self.state = DockingState.IDLE

def main(args=None):
    rclpy.init(args=args)
    node = AutoDockingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
