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

CHARGE_LATCH_FILE = os.environ.get(
    "ROBOT_CHARGE_LATCH_FILE",
    charge_latch_json_path(),
)
MIN_CONTACT_DOCK_DISTANCE = 1.20
DOCK_TIMEOUT_MARGIN_SEC = 10.0

class DockingState(Enum):
    IDLE = "IDLE"
    APPROACHING = "APPROACHING"      # 预想根据深度相机调整机器人位置, 现在跳过该步骤
    ROTATING = "ROTATING"            # 从面向充电桩转到背对充电桩
    DOCKING = "DOCKING"              # 后退, 速度 0.05 m/s
    CHARGING = "CHARGING"
    FAILED = "FAILED"
    LEAVE_CHARGER = "LEAVE_CHARGER"  # 前进三秒, 速度 0.1 m/s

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
        self.state_start_time = self.get_clock().now()
        self.leave_start_xy = None
        self.leave_stop_time = None
        self.dock_start_xy = None
        self.dock_start_yaw = None
        self.robot_linear_x = None
        self.dock_direction_mismatch_count = 0
        self.docking_attempt_id = 0
        self.rotate_aligned_since = None
        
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
        try:
            data = json.loads(msg.data)
            charge_state = data.get("charge_state", {})
            value = charge_state.get("value")
            raw_value = int(value)
            self.charge_state_value = raw_value

            if raw_value == -1:
                return
            if raw_value not in (0, 1):
                self.get_logger().warn(f"Ignoring unknown charge_state value: {raw_value}")
                return

            self.charge_contact_active = (raw_value == 0)
            if self.charge_contact_active and not self.is_connected:
                self.is_connected = True
                self._save_charge_latch()
                self.get_logger().info(
                    f"Charge contact detected: value={raw_value}, dock_latched={self.is_connected}")
            if self.charge_contact_active and self.state == DockingState.DOCKING:
                self.get_logger().info("Charge contact event confirmed for this docking attempt.")
                self._stop_robot()
                self._transition_to(DockingState.CHARGING)
            elif not self.charge_contact_active and self.is_connected:
                self.is_connected = False
                self._save_charge_latch()
                self.get_logger().info(
                    f"Charge contact inactive: value={raw_value}, dock_latched={self.is_connected}")
                if self.state == DockingState.CHARGING:
                    self._transition_to(DockingState.IDLE)
        except (json.JSONDecodeError, TypeError, ValueError):
            self.get_logger().error("Failed to parse alarm_state JSON")

    def _begin_docking_attempt(self):
        """Allocate a monotonically increasing id for one physical attempt."""
        self.docking_attempt_id = int(getattr(self, 'docking_attempt_id', 0)) + 1
        self.dock_direction_mismatch_count = 0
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
        if new_state != DockingState.DOCKING:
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

        if self.dock_start_xy is None or self.dock_start_yaw is None:
            if self.robot_pose is not None:
                self.dock_start_xy = (
                    self.robot_pose.position.x,
                    self.robot_pose.position.y
                )
                self.dock_start_yaw = self._get_yaw(self.robot_pose.orientation)
            elif elapsed > 1.0:
                self.get_logger().error(
                    "Docking aborted: odom pose unavailable, refusing blind reverse.")
                self._stop_robot()
                self._transition_to(DockingState.FAILED)
                return
            else:
                self._stop_robot()
                return

        signed_forward = 0.0
        reverse_distance = 0.0
        if self.robot_pose is not None:
            signed_forward = signed_longitudinal_displacement(
                self.dock_start_xy[0], self.dock_start_xy[1],
                self.dock_start_yaw,
                self.robot_pose.position.x, self.robot_pose.position.y)
            reverse_distance = max(0.0, -signed_forward)

        # Safety rule: docking commands reverse motion.  If fused odometry says
        # the robot is persistently moving forward, do not keep backing blindly
        # for the full distance.  Stop early and leave an actionable diagnostic.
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
                self.get_logger().error(
                    'ODOM_DIRECTION_MISMATCH during docking: '
                    f'command_vx={-abs(float(self.dock_speed)):.3f}, '
                    f'odom_vx={"unavailable" if measured_vx is None else f"{measured_vx:.3f}"}, '
                    f'signed_forward={signed_forward:.3f} m, '
                    f'reverse_distance={reverse_distance:.3f} m, '
                    f'mismatch_cycles={self.dock_direction_mismatch_count}/{mismatch_limit}; '
                    'stopping instead of blind reverse')
                self._stop_robot()
                self._transition_to(DockingState.FAILED)
                return

        if reverse_distance >= dock_distance_limit:
            self.get_logger().warn(
                f"Dock reverse distance reached without charge connection: "
                f"{reverse_distance:.2f} m >= {dock_distance_limit:.2f} m")
            self._stop_robot()
            self._transition_to(DockingState.FAILED)
        elif elapsed > dock_timeout_limit:
            self.get_logger().warn(
                f"Docking timeout reached: {elapsed:.1f}s >= {dock_timeout_limit:.1f}s")
            self._stop_robot()
            self._transition_to(DockingState.FAILED)
        else:
            cmd = Twist()
            cmd.linear.x = -abs(self.dock_speed)
            if self.robot_pose is not None:
                current_yaw = self._get_yaw(self.robot_pose.orientation)
                cmd.angular.z = self._docking_yaw_hold_angular(current_yaw)
            self.cmd_vel_pub.publish(cmd)
            self.get_logger().info(
                f"cmd: {cmd.linear.x:.2f} {cmd.angular.z:.2f}, "
                f"dock_reverse_dist: {reverse_distance:.2f}/{dock_distance_limit:.2f}, "
                f"signed_forward: {signed_forward:.2f}, "
                f"odom_vx: {'n/a' if measured_vx is None else f'{measured_vx:.3f}'}, "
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
