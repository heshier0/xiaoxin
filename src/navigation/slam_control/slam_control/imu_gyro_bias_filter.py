#!/usr/bin/env python3
"""Publish navigation IMU with stationary gyro-z bias suppression."""

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu


class ImuGyroBiasFilter(Node):
    def __init__(self):
        super().__init__('imu_gyro_bias_filter')

        self.declare_parameter('input_topic', '/imu/data_raw')
        self.declare_parameter('output_topic', '/imu/data_nav')
        self.declare_parameter('wheel_odom_topic', '/wheel_odom')
        self.declare_parameter('stationary_linear_threshold_mps', 0.01)
        self.declare_parameter('stationary_angular_threshold_rps', 0.01)
        self.declare_parameter('gyro_stationary_threshold_rps', 0.03)
        self.declare_parameter('gyro_z_deadband_rps', 0.0025)
        self.declare_parameter('bias_alpha', 0.002)
        self.declare_parameter('max_bias_rps', 0.03)
        self.declare_parameter('stationary_timeout_sec', 0.4)

        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value
        wheel_topic = self.get_parameter('wheel_odom_topic').value
        self._stationary_linear_threshold = float(
            self.get_parameter('stationary_linear_threshold_mps').value)
        self._stationary_angular_threshold = float(
            self.get_parameter('stationary_angular_threshold_rps').value)
        self._gyro_stationary_threshold = float(
            self.get_parameter('gyro_stationary_threshold_rps').value)
        self._gyro_z_deadband = float(
            self.get_parameter('gyro_z_deadband_rps').value)
        self._bias_alpha = max(0.0, min(1.0, float(
            self.get_parameter('bias_alpha').value)))
        self._max_bias = abs(float(self.get_parameter('max_bias_rps').value))
        self._stationary_timeout = float(
            self.get_parameter('stationary_timeout_sec').value)

        qos_sensor = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._pub = self.create_publisher(Imu, output_topic, qos_sensor)
        self.create_subscription(Imu, input_topic, self._on_imu, qos_sensor)
        self.create_subscription(Odometry, wheel_topic, self._on_odom, qos_sensor)

        self._last_odom_stamp = None
        self._stationary = False
        self._bias_z = 0.0
        self._sample_count = 0

        self.get_logger().info(
            f'IMU gyro bias filter {input_topic} -> {output_topic} '
            f'(wheel_odom={wheel_topic}, gyro_z_deadband={self._gyro_z_deadband} rad/s, '
            f'bias_alpha={self._bias_alpha}, max_bias={self._max_bias} rad/s)')

    def _on_odom(self, msg: Odometry):
        vx = float(msg.twist.twist.linear.x)
        wz = float(msg.twist.twist.angular.z)
        self._stationary = (
            abs(vx) <= self._stationary_linear_threshold and
            abs(wz) <= self._stationary_angular_threshold
        )
        self._last_odom_stamp = self.get_clock().now()

    def _stationary_recent(self):
        if not self._stationary or self._last_odom_stamp is None:
            return False
        age = (self.get_clock().now() - self._last_odom_stamp).nanoseconds * 1e-9
        return age <= self._stationary_timeout

    def _on_imu(self, msg: Imu):
        out = Imu()
        out.header = msg.header
        out.orientation = msg.orientation
        out.orientation_covariance = msg.orientation_covariance
        out.angular_velocity = msg.angular_velocity
        out.angular_velocity_covariance = msg.angular_velocity_covariance
        out.linear_acceleration = msg.linear_acceleration
        out.linear_acceleration_covariance = msg.linear_acceleration_covariance

        raw_z = float(msg.angular_velocity.z)
        if self._stationary_recent() and math.isfinite(raw_z):
            if abs(raw_z) <= self._gyro_stationary_threshold:
                if self._sample_count == 0:
                    self._bias_z = raw_z
                else:
                    self._bias_z = (
                        (1.0 - self._bias_alpha) * self._bias_z +
                        self._bias_alpha * raw_z
                    )
                self._bias_z = max(-self._max_bias, min(self._max_bias, self._bias_z))
                self._sample_count += 1

        corrected_z = raw_z - self._bias_z
        if abs(corrected_z) <= self._gyro_z_deadband:
            corrected_z = 0.0
        out.angular_velocity.z = corrected_z
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ImuGyroBiasFilter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
