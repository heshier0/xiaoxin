import json
import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Int16MultiArray, String


class RotationSafetyFilter(Node):
    """普通导航维持避障，对桩低速动作按旧流程旁路导航障碍检查。"""

    DOCKING_MOTION_STATES = frozenset({
        'SEARCH_ARUCO', 'VISUAL_APPROACH', 'ODOM_APPROACH', 'TURN_TO_DOCK',
        'BACK_IN_CONTACT', 'CONTACT_CREEP', 'RETRY_FORWARD', 'TURN_TO_MARKER',
    })

    def __init__(self):
        super().__init__('rotation_safety_filter')

        self.declare_parameter('raw_cmd_topic', 'cmd_vel_pre_collision')
        self.declare_parameter('collision_cmd_topic', 'cmd_vel_collision')
        self.declare_parameter('output_cmd_topic', 'cmd_vel')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('docking_bypass_topic', '/docking_collision_bypass')
        self.declare_parameter('ultrasonic_timeout', 0.5)
        self.declare_parameter('front_ultrasonic_stop_m', 0.30)
        self.declare_parameter('rear_ultrasonic_stop_m', 0.15)
        self.declare_parameter('use_depth_obstacles', False)
        self.declare_parameter('linear_epsilon', 0.012)
        self.declare_parameter('angular_epsilon', 0.03)
        self.declare_parameter('blocked_linear_epsilon', 0.01)
        self.declare_parameter('blocked_angular_ratio', 0.25)
        self.declare_parameter('collision_cmd_timeout', 0.6)
        self.declare_parameter('scan_timeout', 0.35)
        self.declare_parameter('min_valid_range', 0.05)
        self.declare_parameter('prediction_time', 0.8)
        self.declare_parameter('min_prediction_angle', 0.18)
        self.declare_parameter('angle_step', 0.0872665)
        self.declare_parameter('footprint_padding', 0.055)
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
        self.blocked_angular_ratio = float(self.get_parameter('blocked_angular_ratio').value)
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
        self._last_scan = None
        self._last_scan_time = 0.0
        self._last_release_log = 0.0
        self._last_block_log = 0.0
        self._docking_bypass = False
        self._docking_state = 'IDLE'
        self._docking_state_time = 0.0
        self._alarm_values = {key: -1 for key in
                              ('urgent_stop', 'front_collision', 'back_collision')}
        self._ultrasonic = None
        self._ultrasonic_time = 0.0
        self.ultrasonic_timeout = float(self.get_parameter('ultrasonic_timeout').value)
        self.front_ultrasonic_stop_m = float(self.get_parameter('front_ultrasonic_stop_m').value)
        self.rear_ultrasonic_stop_m = float(self.get_parameter('rear_ultrasonic_stop_m').value)
        self._last_requested_cmd = Twist()
        self.use_depth_obstacles = bool(self.get_parameter('use_depth_obstacles').value)
        self._depth_status = None
        self._depth_status_time = 0.0

        raw_topic = self.get_parameter('raw_cmd_topic').value
        collision_topic = self.get_parameter('collision_cmd_topic').value
        output_topic = self.get_parameter('output_cmd_topic').value
        scan_topic = self.get_parameter('scan_topic').value
        docking_bypass_topic = self.get_parameter('docking_bypass_topic').value

        self._pub = self.create_publisher(Twist, output_topic, 10)
        self.create_subscription(Twist, raw_topic, self._raw_cmd_cb, 10)
        self.create_subscription(Twist, collision_topic, self._collision_cmd_cb, 10)
        self.create_subscription(LaserScan, scan_topic, self._scan_cb, qos_profile_sensor_data)
        self.create_subscription(Bool, docking_bypass_topic, self._docking_bypass_cb, 10)
        self.create_subscription(String, '/auto_dock/state', self._docking_state_cb, 10)
        self.create_subscription(String, '/alarm_state', self._alarm_cb, 10)
        self.create_subscription(Int16MultiArray, '/ultrasonic_ranges', self._ultrasonic_cb, 10)
        self.create_subscription(String, '/depth_obstacle_filter/status', self._depth_status_cb, 10)
        self.create_timer(0.05, self._safety_watchdog)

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
        if collision_cmd is None:
            return
        if not self._should_consider_release(msg, collision_cmd):
            return
        self._process_collision_cmd(msg, collision_cmd, scan, scan_age, docking_bypass)

    def _scan_cb(self, msg):
        with self._lock:
            self._last_scan = msg
            self._last_scan_time = time.monotonic()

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

    def _ultrasonic_cb(self, msg):
        with self._lock:
            self._ultrasonic = tuple(msg.data)
            self._ultrasonic_time = time.monotonic()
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
        if (self._ultrasonic is None or len(self._ultrasonic) < 5 or
                now - self._ultrasonic_time > self.ultrasonic_timeout):
            return 'ultrasonic unavailable or stale'
        if abs(cmd.linear.x) < 1e-6:
            return ''
        indices = (0, 4) if cmd.linear.x > 0 else (1, 2, 3)
        ranges = [self._ultrasonic[i] / 1000.0 for i in indices
                  if 1 < self._ultrasonic[i] < 32767]
        threshold = (self.front_ultrasonic_stop_m if cmd.linear.x > 0
                     else self.rear_ultrasonic_stop_m)
        if not ranges:
            # 现场会持续上报负量程；它不是障碍距离，也不能独立证明通路安全。
            if (now - self._last_scan_time > self.scan_timeout or
                    not self._scan_is_usable(self._last_scan)):
                return 'ultrasonic ranges unknown and scan unavailable'
        elif min(ranges) < threshold:
            return 'ultrasonic obstacle'
        return ''

    def _publish_safe(self, cmd):
        # 所有出口（包括对桩旁路、旋转放行）共用同一个最终停车判断。
        with self._lock:
            self._last_requested_cmd = cmd
            reason = self._hardware_stop_reason(cmd, time.monotonic())
        self._pub.publish(Twist() if reason else cmd)
        if reason:
            self._log_throttled('_last_block_log', 'Final motion stop: %s' % reason)

    def _safety_watchdog(self):
        with self._lock:
            reason = self._hardware_stop_reason(self._last_requested_cmd, time.monotonic())
        if reason:
            # 传感器更新或超时立即停车，不等待上游再发速度，也不经过平滑器。
            self._pub.publish(Twist())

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

        rotation_requested = (
            abs(raw_cmd.linear.x) <= self.linear_epsilon and
            abs(raw_cmd.angular.z) >= self.angular_epsilon)
        if rotation_requested:
            if scan is None or scan_age > self.scan_timeout:
                self._publish_blocked(Twist(), 'scan unavailable or stale')
                return
            if not self._depth_allows_override():
                self._publish_blocked(Twist(), 'depth obstacle active')
                return
            if not self._rotation_sweep_is_safe(scan, raw_cmd.angular.z):
                self._publish_blocked(Twist(), 'rotation sweep occupied')
                return

        if not self._should_consider_release(raw_cmd, collision_cmd):
            self._publish_safe(collision_cmd)
            return

        if not self._depth_allows_override():
            self._publish_safe(collision_cmd)
            return

        if scan is None or scan_age > self.scan_timeout:
            self._publish_blocked(collision_cmd, 'scan unavailable or stale')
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

        self._publish_blocked(collision_cmd, 'rotation sweep occupied')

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
        angular_was_blocked = collision_angular < max(
            self.angular_epsilon, raw_angular * self.blocked_angular_ratio)
        return collision_linear <= self.blocked_linear_epsilon and angular_was_blocked

    def _scan_is_usable(self, scan):
        return (scan is not None and len(scan.ranges) >= 100 and
                abs(scan.angle_increment) * (len(scan.ranges) - 1) >= 6.0 and
                sum(math.isfinite(r) and max(scan.range_min, self.min_valid_range) < r <= scan.range_max
                    for r in scan.ranges) >= 100)

    def _rotation_sweep_is_safe(self, scan, angular_z):
        if not self._scan_is_usable(scan):
            return False
        total_angle = max(self.min_prediction_angle, abs(angular_z) * self.prediction_time)
        steps = max(1, int(math.ceil(total_angle / self.angle_step)))
        direction = 1.0 if angular_z >= 0.0 else -1.0

        angles = [direction * total_angle * i / steps for i in range(steps + 1)]
        angle = float(scan.angle_min)
        for r in scan.ranges:
            if math.isfinite(r) and r > self.min_valid_range and scan.range_min <= r <= scan.range_max:
                lx = r * math.cos(angle)
                ly = r * math.sin(angle)
                if self.laser_flip_y:
                    ly = -ly
                px = self.laser_offset_x + self.laser_cos_yaw * lx - self.laser_sin_yaw * ly
                py = self.laser_offset_y + self.laser_sin_yaw * lx + self.laser_cos_yaw * ly
                for theta in angles:
                    if self._point_in_rotated_footprint(px, py, theta):
                        return False
            angle += float(scan.angle_increment)
        return True

    def _point_in_rotated_footprint(self, px, py, theta):
        cos_t = math.cos(-theta)
        sin_t = math.sin(-theta)
        local_x = px * cos_t - py * sin_t
        local_y = px * sin_t + py * cos_t
        return self.rear <= local_x <= self.front and abs(local_y) <= self.half_width

    def _publish_blocked(self, collision_cmd, reason):
        self._publish_safe(collision_cmd)
        self._log_throttled('_last_block_log', 'Kept collision stop for yaw: %s' % reason)

    def _log_throttled(self, attr, text):
        now = time.monotonic()
        last = getattr(self, attr)
        if now - last >= self.log_period_sec:
            setattr(self, attr, now)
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
