#!/usr/bin/env python3
"""Integrate differential-drive odometry from robot_control_node /foot_state (mm travel per wheel)."""

import math

import rclpy
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from robot_control_node.msg import FootSideState


def _normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


class WheelOdomFromFoot(Node):
    def __init__(self):
        super().__init__('wheel_odom_from_foot')

        self.declare_parameter('foot_state_topic', '/foot_state')
        self.declare_parameter('wheel_odom_topic', '/wheel_odom')
        self.declare_parameter('wheel_base_m', 0.349)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('max_wheel_delta_m', 2.0)

        foot_topic = self.get_parameter('foot_state_topic').value
        out_topic = self.get_parameter('wheel_odom_topic').value
        self._wheel_base = float(self.get_parameter('wheel_base_m').value)
        self._odom_frame = self.get_parameter('odom_frame').value
        self._base_frame = self.get_parameter('base_frame').value
        self._max_delta = float(self.get_parameter('max_wheel_delta_m').value)

        if self._wheel_base <= 1e-6:
            raise ValueError('wheel_base_m must be positive')

        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._pub = self.create_publisher(Odometry, out_topic, qos)
        self.create_subscription(FootSideState, foot_topic, self._on_foot, qos)

        self._prev_sl = None
        self._prev_sr = None
        self._prev_stamp = None
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._got_warn = False

        self.get_logger().info(
            f'Wheel odometry from {foot_topic} -> {out_topic} '
            f'(wheel_base={self._wheel_base} m, frames {self._odom_frame}/{self._base_frame})')

    @staticmethod
    def _extract_wheel_m(msg: FootSideState):
        left_m = None
        right_m = None
        for j in msg.joints:
            if j.name == 'left_wheel':
                left_m = float(j.pos) / 1000.0
            elif j.name == 'right_wheel':
                right_m = float(j.pos) / 1000.0
        if left_m is not None and right_m is not None:
            return left_m, right_m
        if len(msg.joints) >= 2:
            return float(msg.joints[0].pos) / 1000.0, float(msg.joints[1].pos) / 1000.0
        return None, None

    def _on_foot(self, msg: FootSideState):
        sl, sr = self._extract_wheel_m(msg)
        if sl is None or sr is None:
            if not self._got_warn:
                self.get_logger().warning('foot_state missing left/right wheel joints; skipping')
                self._got_warn = True
            return

        stamp = rclpy.time.Time.from_msg(msg.header.stamp)

        if self._prev_sl is None:
            self._prev_sl = sl
            self._prev_sr = sr
            self._prev_stamp = stamp
            return

        dsl = sl - self._prev_sl
        dsr = sr - self._prev_sr

        if abs(dsl) > self._max_delta or abs(dsr) > self._max_delta:
            self.get_logger().warning(
                f'Wheel step ignored (dsl={dsl:.3f}, dsr={dsr:.3f} m); possible reset or glitch')
            self._prev_sl = sl
            self._prev_sr = sr
            self._prev_stamp = stamp
            return

        self._prev_sl = sl
        self._prev_sr = sr

        ds = 0.5 * (dsl + dsr)
        d_yaw = (dsr - dsl) / self._wheel_base
        yaw_mid = self._yaw + 0.5 * d_yaw

        self._x += ds * math.cos(yaw_mid)
        self._y += ds * math.sin(yaw_mid)
        self._yaw = _normalize_angle(self._yaw + d_yaw)

        dt = (stamp - self._prev_stamp).nanoseconds * 1e-9
        self._prev_stamp = stamp
        vx = 0.0
        wz = 0.0
        if dt > 1e-6:
            vx = ds / dt
            wz = d_yaw / dt

        odom = Odometry()
        odom.header.stamp = msg.header.stamp
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id = self._base_frame
        odom.pose.pose.position.x = self._x
        odom.pose.pose.position.y = self._y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = _yaw_to_quat(self._yaw)
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = 0.0
        odom.twist.twist.linear.z = 0.0
        odom.twist.twist.angular.z = wz

        # Encoder odometry: moderate xy, yaw less trusted than IMU (EKF will blend vyaw from IMU).
        odom.pose.covariance[0] = 0.02
        odom.pose.covariance[7] = 0.02
        odom.pose.covariance[35] = 0.08
        odom.twist.covariance[0] = 0.04
        odom.twist.covariance[35] = 0.06

        self._pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = WheelOdomFromFoot()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
