#!/usr/bin/env python3
# auto_docking_node.py - Refactored ROS 2 Humble Version

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
import math
import json
import os
from enum import Enum

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Empty
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener, TransformException

from slam_control.site_paths import charge_latch_json_path

CHARGE_LATCH_FILE = os.environ.get(
    "ROBOT_CHARGE_LATCH_FILE",
    charge_latch_json_path(),
)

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
        # Max backup in odom XY before giving up (m). Tag0 is ~0.30–0.50 m from pile; default must exceed that.
        self.declare_parameter('dock_distance', 0.62)
        self.declare_parameter('leave_speed', 0.1)
        self.declare_parameter('leave_distance', 0.45)
        self.declare_parameter('leave_timeout', 6.0)
        self.declare_parameter('leave_settle_time', 0.5)
        self.declare_parameter('rotate_yaw_tolerance', 0.035)
        self.declare_parameter('rotate_min_speed', 0.05)
        self.declare_parameter('rotate_max_speed', 0.28)
        self.declare_parameter('dock_speed', 0.05)
        # At dock_speed 0.05 m/s, 0.62 m needs ~12.4 s; keep margin for controller / slip.
        self.declare_parameter('dock_timeout', 20.0)
        self.declare_parameter('use_map_frame_for_rotation', True)
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('rotate_stable_cycles', 3)
        # If true, boot into CHARGING when latch file says connected (robot always powers on docked).
        # Default false: stale latch caused false CHARGING when /alarm_state only publishes on edges.
        self.declare_parameter('restore_charging_from_latch_on_boot', False)
        self.dock_distance = self.get_parameter('dock_distance').value
        self.leave_speed = self.get_parameter('leave_speed').value
        self.leave_distance = self.get_parameter('leave_distance').value
        self.leave_timeout = self.get_parameter('leave_timeout').value
        self.leave_settle_time = self.get_parameter('leave_settle_time').value
        self.rotate_yaw_tolerance = self.get_parameter('rotate_yaw_tolerance').value
        self.rotate_min_speed = self.get_parameter('rotate_min_speed').value
        self.rotate_max_speed = self.get_parameter('rotate_max_speed').value
        self.dock_speed = self.get_parameter('dock_speed').value
        self.dock_timeout = self.get_parameter('dock_timeout').value
        self.use_map_frame_for_rotation = self.get_parameter(
            'use_map_frame_for_rotation').value
        self.global_frame = self.get_parameter('global_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.rotate_stable_cycles = max(
            1, int(self.get_parameter('rotate_stable_cycles').value))
        self.restore_charging_from_latch_on_boot = self.get_parameter(
            'restore_charging_from_latch_on_boot').value

        # --- State Variables ---
        self.state = DockingState.IDLE
        self.robot_pose = None
        self.target_yaw = 0.0
        self._rotate_stable_count = 0
        self._tf_warn_last = None
        self.is_connected = self._load_charge_latch()
        self.charge_state_value = None
        self.state_start_time = self.get_clock().now()
        self.leave_start_xy = None
        self.leave_stop_time = None
        self.dock_start_xy = None
        
        # --- ROS Setup ---
        qos_best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        
        # Pub/Sub
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/docking/status', 10)
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Odom used for dock / leave distance integration (short moves).
        self.create_subscription(Odometry, '/odom', self._odom_cb, qos_best_effort)
        self.create_subscription(String, '/alarm_state', self._alarm_cb, qos_best_effort)
        
        # Services
        self.create_service(Empty, '/start_docking', self._start_srv_cb)
        self.create_service(Empty, '/leave_charger', self._leave_srv_cb)
        
        # Main Loop (10Hz)
        self.create_timer(0.1, self._control_loop)
        self.get_logger().info(
            f"Auto Docking Node Refactored & Ready. charge_connected_latch={self.is_connected} "
            f"restore_charging_from_latch_on_boot={self.restore_charging_from_latch_on_boot}")
        if self.restore_charging_from_latch_on_boot and self.is_connected:
            self._transition_to(DockingState.CHARGING)
            self.get_logger().info(
                "Restored CHARGING from charge latch at startup (restore_charging_from_latch_on_boot=true).")

    # --- Callbacks ---

    def _odom_cb(self, msg):
        self.robot_pose = msg.pose.pose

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

            new_s = (raw_value == 0)
            if self.is_connected != new_s:
                self.is_connected = new_s
                self._save_charge_latch()
                self.get_logger().info(
                    f"Charge state changed: value={raw_value}, connected={self.is_connected}")
        except (json.JSONDecodeError, TypeError, ValueError):
            self.get_logger().error("Failed to parse alarm_state JSON")

    def _start_srv_cb(self, request, response):
        if self.state in (DockingState.IDLE, DockingState.FAILED):
            self._transition_to(DockingState.APPROACHING)
        else:
            self.get_logger().warn(f"Ignoring start_docking while state={self.state.value}")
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
            self._reset_rotation_stability()
        if new_state == DockingState.APPROACHING:
            # Latch may be stale true while robot is at tag0 not touching; /alarm_state is edge-only.
            # Require a new contact edge during this dock session.
            if self.is_connected:
                self.is_connected = False
                self._save_charge_latch()
                self.get_logger().info(
                    "Cleared charge latch at dock sequence start (await contact / alarm edge).")
        if new_state == DockingState.LEAVE_CHARGER:
            # Avoid stale latch + quiet /alarm_state leaving docking stuck in CHARGING after undock.
            if self.is_connected:
                self.is_connected = False
                self._save_charge_latch()
                self.get_logger().info(
                    "Cleared charge latch at leave_charger start (optimistic undock).")
            if self.robot_pose is not None:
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
        elif new_state != DockingState.LEAVE_CHARGER:
            self.leave_start_xy = None
            self.leave_stop_time = None
        if new_state != DockingState.DOCKING:
            self.dock_start_xy = None

    def _stop_robot(self):
        self.get_logger().info(f"cmd: 0 0 0")
        self.cmd_vel_pub.publish(Twist())

    def _get_yaw(self, q):
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def _lookup_map_yaw(self):
        """Yaw of base_link in map (same convention as robot_navigator.getCurrentPose)."""
        try:
            t = self.tf_buffer.lookup_transform(
                self.global_frame,
                self.base_frame,
                Time(),
                timeout=Duration(seconds=0.1))
            r = t.transform.rotation
            return math.atan2(
                2.0 * (r.w * r.z + r.x * r.y),
                1.0 - 2.0 * (r.y * r.y + r.z * r.z))
        except TransformException as e:
            now = self.get_clock().now()
            if (
                self._tf_warn_last is None
                or (now - self._tf_warn_last).nanoseconds > 5e9
            ):
                self.get_logger().warning(
                    f"map yaw lookup failed ({self.global_frame}<-{self.base_frame}): {e}; "
                    "falling back to /odom for this cycle")
                self._tf_warn_last = now
            return None

    def _yaw_for_rotation_control(self):
        """Same frame for approach snapshot and rotate closed-loop (no map/odom mixing)."""
        if self.use_map_frame_for_rotation:
            return self._lookup_map_yaw()
        if self.robot_pose is not None:
            return self._get_yaw(self.robot_pose.orientation)
        return None

    def _reset_rotation_stability(self):
        self._rotate_stable_count = 0

    # --- State Behaviors ---

    def _handle_approaching(self):
        current_yaw = self._yaw_for_rotation_control()
        if current_yaw is None:
            self._stop_robot()
            return
        self.target_yaw = self._normalize_angle(current_yaw - math.pi)
        frame = self.global_frame if self.use_map_frame_for_rotation else "odom(/odom)"
        self.get_logger().info(
            f"Dock rotate target_yaw={self.target_yaw:.3f} rad (snapshot frame={frame})")
        self._transition_to(DockingState.ROTATING)

    def _handle_rotating(self):
        current_yaw = self._yaw_for_rotation_control()
        if current_yaw is None:
            self._stop_robot()
            return
        err = self._normalize_angle(self.target_yaw - current_yaw)

        if abs(err) > self.rotate_yaw_tolerance:
            self._rotate_stable_count = 0
            cmd = Twist()
            angular = 0.6 * err
            angular = max(-self.rotate_max_speed, min(self.rotate_max_speed, angular))
            if abs(angular) < self.rotate_min_speed:
                angular = math.copysign(self.rotate_min_speed, err)
            cmd.angular.z = angular
            self.cmd_vel_pub.publish(cmd)
            self.get_logger().info(
                f"cmd: {cmd.linear.x:.2f} {cmd.angular.z:.2f}, "
                f"current_yaw: {current_yaw:.2f}, target_yaw: {self.target_yaw:.2f}")
        else:
            self._rotate_stable_count += 1
            self._stop_robot()
            if self._rotate_stable_count >= self.rotate_stable_cycles:
                self.get_logger().info(
                    f"Rotation settled after {self.rotate_stable_cycles} stable cycles "
                    f"(last err={err:.4f} rad)")
                self._transition_to(DockingState.DOCKING)

    def _handle_docking(self):
        elapsed = (self.get_clock().now() - self.state_start_time).nanoseconds / 1e9

        if self.is_connected:
            self.get_logger().info("Charge connected.")
            self._stop_robot()
            self._transition_to(DockingState.CHARGING)
            return

        distance_moved = 0.0
        if self.dock_start_xy is not None and self.robot_pose is not None:
            dx = self.robot_pose.position.x - self.dock_start_xy[0]
            dy = self.robot_pose.position.y - self.dock_start_xy[1]
            distance_moved = math.hypot(dx, dy)

        if distance_moved >= self.dock_distance:
            self.get_logger().warn(
                f"Dock distance reached without charge connection: "
                f"{distance_moved:.2f} m >= {self.dock_distance:.2f} m")
            self._stop_robot()
            self._transition_to(DockingState.FAILED)
        elif elapsed > self.dock_timeout:
            self.get_logger().warn("Docking timeout reached.")
            self._stop_robot()
            self._transition_to(DockingState.FAILED)
        else:
            cmd = Twist()
            cmd.linear.x = -abs(self.dock_speed)
            self.cmd_vel_pub.publish(cmd)
            self.get_logger().info(
                f"cmd: {cmd.linear.x:.2f} {cmd.angular.z:.2f}, "
                f"dock_dist: {distance_moved:.2f}/{self.dock_distance:.2f}")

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
            self._stop_robot()
            self.leave_stop_time = self.get_clock().now()
            return

        if elapsed >= self.leave_timeout:
            self.get_logger().warn(
                f"Leave charger timeout reached at {distance_moved:.2f} m, forcing stop.")
            self._stop_robot()
            self.leave_stop_time = self.get_clock().now()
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
                # CHARGING may only be entered from DOCKING (contact while backing) or startup latch
                # above — never from IDLE/FAILED + is_connected here.
                pass
            elif self.state == DockingState.CHARGING:
                if not self.is_connected:
                    self.get_logger().warn("Charging contact lost; returning to IDLE.")
                    self._transition_to(DockingState.IDLE)
            # Status Update
            msg = String()
            msg.data = self.state.value
            self.status_pub.publish(msg)
            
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
