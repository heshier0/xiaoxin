import math
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool


class RotationSafetyFilter(Node):
    """Allow safe in-place yaw commands that were stopped by front-only zones."""

    def __init__(self):
        super().__init__('rotation_safety_filter')

        self.declare_parameter('raw_cmd_topic', 'cmd_vel_pre_collision')
        self.declare_parameter('collision_cmd_topic', 'cmd_vel_collision')
        self.declare_parameter('output_cmd_topic', 'cmd_vel')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('docking_bypass_topic', '/docking_collision_bypass')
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
        self._last_collision_cmd = None
        self._last_collision_time = 0.0
        self._last_scan = None
        self._last_scan_time = 0.0
        self._last_release_log = 0.0
        self._last_block_log = 0.0
        self._docking_bypass = False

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

        self.get_logger().info(
            'rotation_safety_filter active: raw=%s collision=%s output=%s scan=%s docking_bypass=%s'
            % (raw_topic, collision_topic, output_topic, scan_topic, docking_bypass_topic))

    def _raw_cmd_cb(self, msg):
        now = time.monotonic()
        with self._lock:
            self._last_raw_cmd = msg
            collision_cmd = self._last_collision_cmd
            collision_age = now - self._last_collision_time
            scan = self._last_scan
            scan_age = now - self._last_scan_time
            docking_bypass = self._docking_bypass

        if collision_cmd is None or collision_age <= self.collision_cmd_timeout:
            return
        if not self._should_consider_release(msg, collision_cmd):
            return
        self._process_collision_cmd(msg, collision_cmd, scan, scan_age, docking_bypass)

    def _scan_cb(self, msg):
        with self._lock:
            self._last_scan = msg
            self._last_scan_time = time.monotonic()

    def _docking_bypass_cb(self, msg):
        with self._lock:
            previous = self._docking_bypass
            self._docking_bypass = bool(msg.data)
        if previous != bool(msg.data):
            self.get_logger().warn('docking_collision_bypass = %s' % str(bool(msg.data)).lower())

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
            self._pub.publish(raw_cmd)
            self._log_throttled(
                '_last_release_log',
                'Released raw docking command under docking_collision_bypass: vx=%.3f wz=%.3f'
                % (raw_cmd.linear.x, raw_cmd.angular.z))
            return

        if not self._should_consider_release(raw_cmd, collision_cmd):
            self._pub.publish(collision_cmd)
            return

        if scan is None or scan_age > self.scan_timeout:
            self._publish_blocked(collision_cmd, 'scan unavailable or stale')
            return

        if self._rotation_sweep_is_safe(scan, raw_cmd.angular.z):
            released = Twist()
            released.angular.z = self._clamp(raw_cmd.angular.z, -self.max_released_angular_speed,
                                             self.max_released_angular_speed)
            self._pub.publish(released)
            self._log_throttled(
                '_last_release_log',
                'Released in-place yaw command %.3f rad/s after sweep check' % released.angular.z)
            return

        self._publish_blocked(collision_cmd, 'rotation sweep occupied')

    def _is_docking_bypass_command(self, raw_cmd):
        reverse_or_rotate = (
            raw_cmd.linear.x <= self.linear_epsilon and
            (abs(raw_cmd.linear.x) >= self.linear_epsilon or
             abs(raw_cmd.angular.z) >= self.angular_epsilon)
        )
        return reverse_or_rotate and abs(raw_cmd.linear.y) <= self.linear_epsilon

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

    def _rotation_sweep_is_safe(self, scan, angular_z):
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
        self._pub.publish(collision_cmd)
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
