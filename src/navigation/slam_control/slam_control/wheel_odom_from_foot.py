#!/usr/bin/env python3
"""Integrate differential-drive odometry from robot_control_node /foot_state (mm travel per wheel)."""

import json
import math
import statistics
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy

from robot_control_node.msg import FootSideState
from slam_control.motion_consistency import directions_disagree, motion_sign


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
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('linear_source', 'foot_speed')
        self.declare_parameter('cmd_vel_timeout_sec', 0.5)
        self.declare_parameter('integrate_pose', False)
        self.declare_parameter('wheel_base_m', 0.349)
        self.declare_parameter('wheel_diameter_m', 0.245)
        self.declare_parameter('gear_ratio', 50.0)
        self.declare_parameter('foot_speed_linear_scale', 1.0)
        self.declare_parameter('foot_speed_angular_scale', 1.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('min_integration_dt_sec', 0.06)
        self.declare_parameter('max_wheel_delta_m', 0.50)
        self.declare_parameter('max_wheel_speed_mps', 1.50)
        self.declare_parameter('max_wheel_accel_mps2', 5.0)
        self.declare_parameter('feedback_encoder_residual_warn_mps', 0.35)
        self.declare_parameter('feedback_encoder_residual_reject_mps', 0.90)
        self.declare_parameter('feedback_encoder_ratio_min_speed_mps', 0.08)
        self.declare_parameter('feedback_encoder_ratio_history_size', 40)
        self.declare_parameter('feedback_encoder_ratio_log_every', 20)
        self.declare_parameter('reject_feedback_encoder_mismatch', False)
        self.declare_parameter('direction_check_cmd_min_speed_mps', 0.02)
        self.declare_parameter('direction_check_measured_min_speed_mps', 0.015)
        self.declare_parameter('direction_mismatch_consecutive', 3)
        self.declare_parameter('direction_diag_log_every', 20)
        self.declare_parameter('feedback_sign_repair_from_encoder', True)
        self.declare_parameter('feedback_sign_repair_max_abs_cmd_wz', 0.10)
        self.declare_parameter('max_linear_speed_mps', 1.20)
        self.declare_parameter('max_yaw_rate_rps', 4.50)
        self.declare_parameter('sync_reset_delta_tolerance_m', 0.08)
        self.declare_parameter('sync_reset_ratio_tolerance', 0.35)
        self.declare_parameter('stamp_source', 'node_now')

        foot_topic = self.get_parameter('foot_state_topic').value
        out_topic = self.get_parameter('wheel_odom_topic').value
        cmd_topic = self.get_parameter('cmd_vel_topic').value
        self._linear_source = str(self.get_parameter('linear_source').value)
        self._cmd_vel_timeout = float(self.get_parameter('cmd_vel_timeout_sec').value)
        self._integrate_pose = bool(self.get_parameter('integrate_pose').value)
        self._wheel_base = float(self.get_parameter('wheel_base_m').value)
        self._wheel_radius = 0.5 * float(self.get_parameter('wheel_diameter_m').value)
        self._gear_ratio = float(self.get_parameter('gear_ratio').value)
        self._foot_speed_linear_scale = float(
            self.get_parameter('foot_speed_linear_scale').value)
        self._foot_speed_angular_scale = float(
            self.get_parameter('foot_speed_angular_scale').value)
        self._odom_frame = self.get_parameter('odom_frame').value
        self._base_frame = self.get_parameter('base_frame').value
        self._min_integration_dt = float(self.get_parameter('min_integration_dt_sec').value)
        self._max_delta = float(self.get_parameter('max_wheel_delta_m').value)
        self._max_wheel_speed = float(self.get_parameter('max_wheel_speed_mps').value)
        self._max_wheel_accel = float(self.get_parameter('max_wheel_accel_mps2').value)
        self._feedback_encoder_residual_warn = float(
            self.get_parameter('feedback_encoder_residual_warn_mps').value)
        self._feedback_encoder_residual_reject = float(
            self.get_parameter('feedback_encoder_residual_reject_mps').value)
        self._feedback_encoder_ratio_min_speed = float(
            self.get_parameter('feedback_encoder_ratio_min_speed_mps').value)
        ratio_history_size = max(5, int(
            self.get_parameter('feedback_encoder_ratio_history_size').value))
        self._feedback_encoder_ratio_log_every = max(1, int(
            self.get_parameter('feedback_encoder_ratio_log_every').value))
        self._reject_feedback_encoder_mismatch = bool(
            self.get_parameter('reject_feedback_encoder_mismatch').value)
        self._direction_cmd_min_speed = float(
            self.get_parameter('direction_check_cmd_min_speed_mps').value)
        self._direction_measured_min_speed = float(
            self.get_parameter('direction_check_measured_min_speed_mps').value)
        self._direction_mismatch_consecutive = max(1, int(
            self.get_parameter('direction_mismatch_consecutive').value))
        self._direction_diag_log_every = max(1, int(
            self.get_parameter('direction_diag_log_every').value))
        self._feedback_sign_repair_enabled = bool(
            self.get_parameter('feedback_sign_repair_from_encoder').value)
        self._feedback_sign_repair_max_abs_cmd_wz = abs(float(
            self.get_parameter('feedback_sign_repair_max_abs_cmd_wz').value))
        self._max_linear_speed = float(self.get_parameter('max_linear_speed_mps').value)
        self._max_yaw_rate = float(self.get_parameter('max_yaw_rate_rps').value)
        self._sync_reset_delta_tol = float(
            self.get_parameter('sync_reset_delta_tolerance_m').value)
        self._sync_reset_ratio_tol = float(
            self.get_parameter('sync_reset_ratio_tolerance').value)
        self._stamp_source = str(self.get_parameter('stamp_source').value)

        if self._wheel_base <= 1e-6:
            raise ValueError('wheel_base_m must be positive')
        if self._wheel_radius <= 1e-6:
            raise ValueError('wheel_diameter_m must be positive')
        if self._gear_ratio <= 1e-6:
            raise ValueError('gear_ratio must be positive')

        qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._pub = self.create_publisher(Odometry, out_topic, qos)
        self._diag_pub = self.create_publisher(
            String, '/wheel_odom/diagnostics', 10)
        self.create_subscription(FootSideState, foot_topic, self._on_foot, qos)
        self.create_subscription(Twist, cmd_topic, self._on_cmd_vel, 10)

        self._prev_sl = None
        self._prev_sr = None
        self._prev_stamp = None
        self._last_pub_stamp = None
        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._got_warn = False
        self._stamp_warn_count = 0
        self._glitch_warn_count = 0
        self._single_hold_warn_count = 0
        self._sync_reset_warn_count = 0
        self._feedback_glitch_warn_count = 0
        self._feedback_encoder_warn_count = 0
        self._feedback_encoder_ratio_count = 0
        self._direction_diag_count = 0
        self._feedback_cmd_direction_mismatch_count = 0
        self._encoder_cmd_direction_mismatch_count = 0
        self._feedback_encoder_direction_mismatch_count = 0
        self._feedback_sign_repair_candidate_count = 0
        self._feedback_sign_repair_applied_count = 0
        self._feedback_encoder_left_ratios = deque(maxlen=ratio_history_size)
        self._feedback_encoder_right_ratios = deque(maxlen=ratio_history_size)
        self._prev_feedback_left_mps = None
        self._prev_feedback_right_mps = None
        self._last_cmd_vel = Twist()
        self._last_cmd_vel_stamp = None

        self.get_logger().info(
            f'Wheel odometry from {foot_topic} -> {out_topic} '
            f'(linear_source={self._linear_source}, cmd_vel_topic={cmd_topic}, '
            f'cmd_vel_timeout={self._cmd_vel_timeout}s, '
            f'integrate_pose={self._integrate_pose}, '
            f'wheel_base={self._wheel_base} m, wheel_radius={self._wheel_radius} m, '
            f'gear_ratio={self._gear_ratio}, '
            f'foot_speed_linear_scale={self._foot_speed_linear_scale}, '
            f'foot_speed_angular_scale={self._foot_speed_angular_scale}, '
            f'frames {self._odom_frame}/{self._base_frame}, '
            f'stamp_source={self._stamp_source}, min_integration_dt={self._min_integration_dt}s, '
            f'max_wheel_delta={self._max_delta}m, '
            f'max_wheel_speed={self._max_wheel_speed}m/s, '
            f'max_wheel_accel={self._max_wheel_accel}m/s^2, '
            f'feedback_encoder_residual_warn={self._feedback_encoder_residual_warn}m/s, '
            f'feedback_encoder_residual_reject={self._feedback_encoder_residual_reject}m/s, '
            f'feedback_encoder_ratio_min_speed={self._feedback_encoder_ratio_min_speed}m/s, '
            f'reject_feedback_encoder_mismatch={self._reject_feedback_encoder_mismatch}, '
            f'max_linear_speed={self._max_linear_speed}m/s, '
            f'max_yaw_rate={self._max_yaw_rate}rad/s, '
            f'sync_reset_delta_tolerance={self._sync_reset_delta_tol}m, '
            f'sync_reset_ratio_tolerance={self._sync_reset_ratio_tol})')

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

    @staticmethod
    def _extract_wheel_feedback(msg: FootSideState):
        wheels = {}
        for j in msg.joints:
            if j.name:
                wheels[j.name] = j
        if 'left_wheel' in wheels and 'right_wheel' in wheels:
            return wheels['left_wheel'], wheels['right_wheel']
        if len(msg.joints) >= 2:
            return msg.joints[0], msg.joints[1]
        return None, None

    def _on_foot(self, msg: FootSideState):
        sl, sr = self._extract_wheel_m(msg)
        if sl is None or sr is None:
            if not self._got_warn:
                self.get_logger().warning('foot_state missing left/right wheel joints; skipping')
                self._got_warn = True
            return

        stamp = self._select_stamp(msg)

        if self._prev_sl is None:
            self._prev_sl = sl
            self._prev_sr = sr
            self._prev_stamp = stamp
            return

        dsl = sl - self._prev_sl
        dsr = sr - self._prev_sr
        dt = (stamp - self._prev_stamp).nanoseconds * 1e-9

        if dt < self._min_integration_dt:
            return

        left_bad = self._wheel_step_bad(dsl, dt)
        right_bad = self._wheel_step_bad(dsr, dt)

        if self._linear_source == 'cmd_vel':
            self._log_encoder_anomalies(left_bad, right_bad, dsl, dsr, dt)
            self._prev_sl = sl
            self._prev_sr = sr
            self._integrate_and_publish(*self._command_twist(stamp), dt, stamp)
            self._prev_stamp = stamp
            return

        if self._linear_source == 'foot_speed':
            self._log_encoder_anomalies(left_bad, right_bad, dsl, dsr, dt)
            encoder_left_speed = None if left_bad else dsl / dt
            encoder_right_speed = None if right_bad else dsr / dt
            feedback = self._foot_speed_twist(
                msg, dt, encoder_left_speed, encoder_right_speed, stamp)
            self._prev_sl = sl
            self._prev_sr = sr
            self._prev_stamp = stamp
            if feedback is None:
                return
            vx, wz, left_speed, right_speed = feedback
            self._integrate_and_publish(
                vx, wz, dt, stamp, left_speed, right_speed)
            return

        if left_bad and right_bad:
            if self._is_synchronized_reset(dsl, dsr):
                if self._sync_reset_warn_count < 20 or self._sync_reset_warn_count % 50 == 0:
                    self.get_logger().warning(
                        'Wheel synchronized encoder jump treated as reset '
                        f'(dt={dt:.4f}s, dsl={dsl:.3f}m, dsr={dsr:.3f}m)')
                self._sync_reset_warn_count += 1
            else:
                if self._glitch_warn_count < 20 or self._glitch_warn_count % 50 == 0:
                    self.get_logger().warning(
                        'Wheel dual asynchronous jump ignored '
                        f'(dt={dt:.4f}s, dsl={dsl:.3f}m, dsr={dsr:.3f}m, '
                        f'vl={dsl / dt:.2f}m/s, vr={dsr / dt:.2f}m/s)')
                self._glitch_warn_count += 1
            self._prev_sl = sl
            self._prev_sr = sr
            self._prev_stamp = stamp
            return

        if left_bad or right_bad:
            raw_dsl = dsl
            raw_dsr = dsr
            if self._single_hold_warn_count < 20 or self._single_hold_warn_count % 50 == 0:
                held = 'left' if left_bad else 'right'
                self.get_logger().warning(
                    f'Wheel single-side jump held at previous pose, baseline advanced for {held} '
                    f'(dt={dt:.4f}s, raw_dsl={raw_dsl:.3f}m, raw_dsr={raw_dsr:.3f}m, '
                    f'vl={raw_dsl / dt:.2f}m/s, vr={raw_dsr / dt:.2f}m/s)')
            self._single_hold_warn_count += 1
            self._prev_sl = sl
            self._prev_sr = sr
            self._prev_stamp = stamp
            return

        vx, wz = self._encoder_twist(dsl, dsr, dt)
        left_speed = 0.0
        right_speed = 0.0
        if dt > 1e-6:
            left_speed = dsl / dt
            right_speed = dsr / dt

        self._integrate_and_publish(vx, wz, dt, stamp)
        self._prev_sl = sl
        self._prev_sr = sr
        self._prev_stamp = stamp

    def _encoder_twist(self, dsl: float, dsr: float, dt: float):
        ds = 0.5 * (dsl + dsr)
        d_yaw = (dsr - dsl) / self._wheel_base
        if dt <= 1e-6:
            return 0.0, 0.0
        return ds / dt, d_yaw / dt

    def _integrate_and_publish(self, vx: float, wz: float, dt: float, stamp,
                               left_speed=None, right_speed=None):
        ds = vx * dt
        d_yaw = wz * dt
        if left_speed is None or right_speed is None:
            half_delta = 0.5 * wz * self._wheel_base
            left_speed = vx - half_delta
            right_speed = vx + half_delta

        if dt <= 1e-6 or (
                abs(left_speed) > self._max_wheel_speed or
                abs(right_speed) > self._max_wheel_speed or
                abs(vx) > self._max_linear_speed or
                abs(wz) > self._max_yaw_rate):
            if self._glitch_warn_count < 20 or self._glitch_warn_count % 50 == 0:
                self.get_logger().warning(
                    'Wheel odom aggregate glitch ignored '
                    f'(dt={dt:.4f}s, vx={vx:.2f}m/s, wz={wz:.2f}rad/s, '
                    f'vl={left_speed:.2f}m/s, vr={right_speed:.2f}m/s, '
                    f'vx={vx:.2f}m/s, wz={wz:.2f}rad/s)')
            self._glitch_warn_count += 1
            return

        if self._integrate_pose:
            yaw_mid = self._yaw + 0.5 * d_yaw
            self._x += ds * math.cos(yaw_mid)
            self._y += ds * math.sin(yaw_mid)
            self._yaw = _normalize_angle(self._yaw + d_yaw)

        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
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

        odom.pose.covariance[0] = 0.02
        odom.pose.covariance[7] = 0.02
        odom.pose.covariance[35] = 0.08
        odom.twist.covariance[0] = 0.04
        odom.twist.covariance[35] = 0.06

        self._pub.publish(odom)

    def _on_cmd_vel(self, msg: Twist):
        self._last_cmd_vel = msg
        self._last_cmd_vel_stamp = self.get_clock().now()

    def _command_twist(self, stamp):
        if self._last_cmd_vel_stamp is None:
            return 0.0, 0.0
        age = (stamp - self._last_cmd_vel_stamp).nanoseconds * 1e-9
        if age > self._cmd_vel_timeout:
            return 0.0, 0.0
        vx = max(-self._max_linear_speed,
                 min(self._max_linear_speed, float(self._last_cmd_vel.linear.x)))
        wz = max(-self._max_yaw_rate,
                 min(self._max_yaw_rate, float(self._last_cmd_vel.angular.z)))
        return vx, wz

    def _reconcile_feedback_sign_from_encoder(
            self, cmd_vx, cmd_wz, left_mps, right_mps,
            encoder_left_speed, encoder_right_speed):
        """Repair only a proven global feedback-sign inversion.

        Encoder *magnitude* remains diagnostic-only.  Its sign is used only
        when both encoder wheels agree with the commanded straight-line
        direction while both MCU feedback wheels agree with each other in the
        opposite direction for several consecutive samples.
        """
        cmd_sign = motion_sign(cmd_vx, self._direction_cmd_min_speed)
        left_feedback_sign = motion_sign(
            left_mps, self._direction_measured_min_speed)
        right_feedback_sign = motion_sign(
            right_mps, self._direction_measured_min_speed)
        left_encoder_sign = (
            0 if encoder_left_speed is None else motion_sign(
                encoder_left_speed, self._direction_measured_min_speed))
        right_encoder_sign = (
            0 if encoder_right_speed is None else motion_sign(
                encoder_right_speed, self._direction_measured_min_speed))

        candidate = (
            self._feedback_sign_repair_enabled and
            cmd_sign != 0 and
            abs(float(cmd_wz)) <= self._feedback_sign_repair_max_abs_cmd_wz and
            left_encoder_sign == cmd_sign and
            right_encoder_sign == cmd_sign and
            left_feedback_sign == -cmd_sign and
            right_feedback_sign == -cmd_sign)
        if candidate:
            self._feedback_sign_repair_candidate_count += 1
        else:
            self._feedback_sign_repair_candidate_count = 0

        if self._feedback_sign_repair_candidate_count < self._direction_mismatch_consecutive:
            return left_mps, right_mps, False

        repaired_left = math.copysign(abs(left_mps), float(encoder_left_speed))
        repaired_right = math.copysign(abs(right_mps), float(encoder_right_speed))
        self._feedback_sign_repair_applied_count += 1
        if (
                self._feedback_sign_repair_applied_count <= 5 or
                self._feedback_sign_repair_applied_count % 20 == 0):
            self.get_logger().warning(
                'ODOM_FEEDBACK_SIGN_REPAIR applied using encoder direction only '
                f'(cmd_vx={cmd_vx:.3f} cmd_wz={cmd_wz:.3f} '
                f'raw_feedback=({left_mps:.3f},{right_mps:.3f}) '
                f'encoder=({encoder_left_speed:.3f},{encoder_right_speed:.3f}) '
                f'repaired_feedback=({repaired_left:.3f},{repaired_right:.3f}) '
                f'candidates={self._feedback_sign_repair_candidate_count})')
        return repaired_left, repaired_right, True

    def _publish_direction_diagnostic(
            self, cmd_vx, feedback_left, feedback_right,
            encoder_left, encoder_right, output_vx, sign_repair_applied=False):
        """Publish signed motion evidence without silently changing odometry."""
        feedback_vx = 0.5 * (feedback_left + feedback_right)
        encoder_vx = None
        if encoder_left is not None and encoder_right is not None:
            encoder_vx = 0.5 * (encoder_left + encoder_right)

        feedback_cmd_bad = directions_disagree(
            cmd_vx, feedback_vx, self._direction_cmd_min_speed,
            self._direction_measured_min_speed)
        encoder_cmd_bad = (
            encoder_vx is not None and directions_disagree(
                cmd_vx, encoder_vx, self._direction_cmd_min_speed,
                self._direction_measured_min_speed))
        feedback_encoder_bad = (
            encoder_vx is not None and
            motion_sign(feedback_vx, self._direction_measured_min_speed) != 0 and
            motion_sign(encoder_vx, self._direction_measured_min_speed) != 0 and
            motion_sign(feedback_vx, self._direction_measured_min_speed) !=
            motion_sign(encoder_vx, self._direction_measured_min_speed))

        self._feedback_cmd_direction_mismatch_count = (
            self._feedback_cmd_direction_mismatch_count + 1
            if feedback_cmd_bad else 0)
        self._encoder_cmd_direction_mismatch_count = (
            self._encoder_cmd_direction_mismatch_count + 1
            if encoder_cmd_bad else 0)
        self._feedback_encoder_direction_mismatch_count = (
            self._feedback_encoder_direction_mismatch_count + 1
            if feedback_encoder_bad else 0)
        self._direction_diag_count += 1

        payload = {
            'cmd_vx': round(float(cmd_vx), 6),
            'feedback_left_mps': round(float(feedback_left), 6),
            'feedback_right_mps': round(float(feedback_right), 6),
            'feedback_vx': round(float(feedback_vx), 6),
            'encoder_left_mps': None if encoder_left is None else round(float(encoder_left), 6),
            'encoder_right_mps': None if encoder_right is None else round(float(encoder_right), 6),
            'encoder_vx': None if encoder_vx is None else round(float(encoder_vx), 6),
            'output_vx': round(float(output_vx), 6),
            'sign_repair_applied': bool(sign_repair_applied),
            'feedback_cmd_mismatch_cycles': self._feedback_cmd_direction_mismatch_count,
            'encoder_cmd_mismatch_cycles': self._encoder_cmd_direction_mismatch_count,
            'feedback_encoder_mismatch_cycles': self._feedback_encoder_direction_mismatch_count,
        }
        msg = String()
        msg.data = json.dumps(payload, separators=(',', ':'))
        self._diag_pub.publish(msg)

        threshold = self._direction_mismatch_consecutive
        persistent = (
            self._feedback_cmd_direction_mismatch_count >= threshold or
            self._encoder_cmd_direction_mismatch_count >= threshold or
            self._feedback_encoder_direction_mismatch_count >= threshold)
        periodic = (
            abs(float(cmd_vx)) >= self._direction_cmd_min_speed and
            self._direction_diag_count % self._direction_diag_log_every == 0)
        if persistent or periodic:
            message = (
                'ODOM_DIRECTION_DIAGNOSTIC '
                f'cmd_vx={cmd_vx:.3f} '
                f'feedback=({feedback_left:.3f},{feedback_right:.3f}) '
                f'feedback_vx={feedback_vx:.3f} '
                f'encoder=({"n/a" if encoder_left is None else f"{encoder_left:.3f}"},'
                f'{"n/a" if encoder_right is None else f"{encoder_right:.3f}"}) '
                f'encoder_vx={"n/a" if encoder_vx is None else f"{encoder_vx:.3f}"} '
                f'output_vx={output_vx:.3f} '
                f'sign_repair={"true" if sign_repair_applied else "false"} '
                f'mismatch_cycles(cmd_feedback={self._feedback_cmd_direction_mismatch_count},'
                f'cmd_encoder={self._encoder_cmd_direction_mismatch_count},'
                f'feedback_encoder={self._feedback_encoder_direction_mismatch_count})')
            # rclpy 按调用位置缓存日志级别，不同级别必须使用不同调用位置。
            if persistent:
                self.get_logger().error(message)
            else:
                self.get_logger().debug(message)

    def _foot_speed_twist(self, msg: FootSideState, dt: float,
                          encoder_left_speed=None, encoder_right_speed=None,
                          stamp=None):
        """Convert MCU-reported *actual* motor feedback speed to chassis twist.

        The 0x0103/0x010B fields are actual feedback RPM.  We still validate
        each wheel independently so a transient MCU/transport sample cannot
        become a false odometry impulse.  Encoder-derived speed is used only
        as a diagnostic cross-check by default; it can be promoted to a reject
        gate after field calibration.
        """
        left, right = self._extract_wheel_feedback(msg)
        if left is None or right is None:
            return None

        if int(left.servo_state) == 0 or int(right.servo_state) == 0:
            if self._single_hold_warn_count < 20 or self._single_hold_warn_count % 50 == 0:
                self.get_logger().warning(
                    'Foot speed odom held at zero because a wheel servo is disabled '
                    f'(left_servo={int(left.servo_state)}, right_servo={int(right.servo_state)})')
            self._single_hold_warn_count += 1
            self._prev_feedback_left_mps = 0.0
            self._prev_feedback_right_mps = 0.0
            return 0.0, 0.0, 0.0, 0.0

        left_motor_rpm = float(left.speed)
        right_motor_rpm = float(right.speed)
        left_wheel_rpm = left_motor_rpm / self._gear_ratio
        right_wheel_rpm = right_motor_rpm / self._gear_ratio
        rpm_to_mps = (2.0 * math.pi * self._wheel_radius) / 60.0
        left_mps = left_wheel_rpm * rpm_to_mps
        right_mps = right_wheel_rpm * rpm_to_mps
        raw_left_mps = left_mps
        raw_right_mps = right_mps
        command_stamp = stamp if stamp is not None else self.get_clock().now()
        cmd_vx, cmd_wz = self._command_twist(command_stamp)

        feedback_bad = (
            not math.isfinite(left_mps) or not math.isfinite(right_mps) or
            abs(left_mps) > self._max_wheel_speed or
            abs(right_mps) > self._max_wheel_speed)
        if (
                not feedback_bad and dt > 1e-6 and
                self._prev_feedback_left_mps is not None and
                self._prev_feedback_right_mps is not None):
            left_accel = abs(left_mps - self._prev_feedback_left_mps) / dt
            right_accel = abs(right_mps - self._prev_feedback_right_mps) / dt
            feedback_bad = (
                left_accel > self._max_wheel_accel or
                right_accel > self._max_wheel_accel)
            if feedback_bad and (
                    self._feedback_glitch_warn_count < 20 or
                    self._feedback_glitch_warn_count % 50 == 0):
                self.get_logger().warning(
                    'MCU wheel-speed feedback acceleration glitch ignored '
                    f'(dt={dt:.4f}s, left={left_mps:.3f}m/s, right={right_mps:.3f}m/s, '
                    f'left_accel={left_accel:.2f}m/s^2, right_accel={right_accel:.2f}m/s^2)')

        if feedback_bad:
            if self._feedback_glitch_warn_count < 20 or self._feedback_glitch_warn_count % 50 == 0:
                self.get_logger().warning(
                    'MCU wheel-speed feedback sample rejected '
                    f'(left_rpm={left_motor_rpm:.1f}, right_rpm={right_motor_rpm:.1f}, '
                    f'left={left_mps:.3f}m/s, right={right_mps:.3f}m/s)')
            self._feedback_glitch_warn_count += 1
            # Do not advance the accepted feedback baseline on a rejected sample.
            return None

        left_mps, right_mps, sign_repair_applied = (
            self._reconcile_feedback_sign_from_encoder(
                cmd_vx, cmd_wz, left_mps, right_mps,
                encoder_left_speed, encoder_right_speed))

        mismatch = False
        residual_left = residual_right = 0.0
        if encoder_left_speed is not None and encoder_right_speed is not None:
            residual_left = abs(raw_left_mps - encoder_left_speed)
            residual_right = abs(raw_right_mps - encoder_right_speed)
            max_residual = max(residual_left, residual_right)
            if max_residual > self._feedback_encoder_residual_warn:
                if self._feedback_encoder_warn_count < 20 or self._feedback_encoder_warn_count % 50 == 0:
                    self.get_logger().warning(
                        'Wheel feedback/encoder speed mismatch '
                        f'(feedback=({raw_left_mps:.3f},{raw_right_mps:.3f})m/s, '
                        f'encoder=({encoder_left_speed:.3f},{encoder_right_speed:.3f})m/s, '
                        f'residual=({residual_left:.3f},{residual_right:.3f})m/s)')
                self._feedback_encoder_warn_count += 1
            mismatch = max_residual > self._feedback_encoder_residual_reject

            # Estimate encoder-position scale relative to MCU actual speed.
            # This is diagnostic only: no scale is auto-applied because either
            # side may still require field calibration. Use signed magnitudes
            # only when both estimates are moving fast enough to avoid noisy
            # near-zero ratios.
            if (abs(raw_left_mps) >= self._feedback_encoder_ratio_min_speed and
                    abs(raw_right_mps) >= self._feedback_encoder_ratio_min_speed and
                    abs(encoder_left_speed) >= self._feedback_encoder_ratio_min_speed and
                    abs(encoder_right_speed) >= self._feedback_encoder_ratio_min_speed):
                left_ratio = abs(encoder_left_speed / raw_left_mps)
                right_ratio = abs(encoder_right_speed / raw_right_mps)
                if math.isfinite(left_ratio) and math.isfinite(right_ratio):
                    self._feedback_encoder_left_ratios.append(left_ratio)
                    self._feedback_encoder_right_ratios.append(right_ratio)
                    self._feedback_encoder_ratio_count += 1
                    if (
                            len(self._feedback_encoder_left_ratios) >= 5 and
                            self._feedback_encoder_ratio_count %
                            self._feedback_encoder_ratio_log_every == 0):
                        left_median = statistics.median(
                            self._feedback_encoder_left_ratios)
                        right_median = statistics.median(
                            self._feedback_encoder_right_ratios)
                        self.get_logger().warning(
                            'ENCODER_SCALE_DIAGNOSTIC diagnostic_only=true '
                            f'samples={len(self._feedback_encoder_left_ratios)} '
                            f'encoder_over_feedback_median=({left_median:.4f},'
                            f'{right_median:.4f}) current=({left_ratio:.4f},'
                            f'{right_ratio:.4f}); calibrate encoder_counts_per_motor_rev '
                            'before enabling encoder distance as an odometry source')

        if mismatch and self._reject_feedback_encoder_mismatch:
            if self._feedback_glitch_warn_count < 20 or self._feedback_glitch_warn_count % 50 == 0:
                self.get_logger().warning(
                    'MCU wheel-speed feedback rejected by encoder consistency gate '
                    f'(residual_left={residual_left:.3f}m/s, residual_right={residual_right:.3f}m/s)')
            self._feedback_glitch_warn_count += 1
            return None

        self._prev_feedback_left_mps = raw_left_mps
        self._prev_feedback_right_mps = raw_right_mps

        vx = 0.5 * (left_mps + right_mps) * self._foot_speed_linear_scale
        wz = ((right_mps - left_mps) / self._wheel_base) * self._foot_speed_angular_scale
        self._publish_direction_diagnostic(
            cmd_vx, raw_left_mps, raw_right_mps,
            encoder_left_speed, encoder_right_speed, vx,
            sign_repair_applied=sign_repair_applied)
        return vx, wz, left_mps, right_mps

    def _log_encoder_anomalies(self, left_bad: bool, right_bad: bool,
                               dsl: float, dsr: float, dt: float):
        if left_bad and right_bad:
            if self._is_synchronized_reset(dsl, dsr):
                if self._sync_reset_warn_count < 20 or self._sync_reset_warn_count % 50 == 0:
                    self.get_logger().warning(
                        f'Encoder synchronized jump observed; {self._linear_source} odom ignores encoder distance '
                        f'(dt={dt:.4f}s, dsl={dsl:.3f}m, dsr={dsr:.3f}m)')
                self._sync_reset_warn_count += 1
            else:
                if self._glitch_warn_count < 20 or self._glitch_warn_count % 50 == 0:
                    self.get_logger().warning(
                        f'Encoder dual asynchronous jump observed; {self._linear_source} odom ignores encoder distance '
                        f'(dt={dt:.4f}s, dsl={dsl:.3f}m, dsr={dsr:.3f}m, '
                        f'vl={dsl / dt:.2f}m/s, vr={dsr / dt:.2f}m/s)')
                self._glitch_warn_count += 1
        elif left_bad or right_bad:
            if self._single_hold_warn_count < 20 or self._single_hold_warn_count % 50 == 0:
                held = 'left' if left_bad else 'right'
                self.get_logger().warning(
                    f'Encoder single-side jump observed on {held}; {self._linear_source} odom ignores encoder distance '
                    f'(dt={dt:.4f}s, raw_dsl={dsl:.3f}m, raw_dsr={dsr:.3f}m, '
                    f'vl={dsl / dt:.2f}m/s, vr={dsr / dt:.2f}m/s)')
            self._single_hold_warn_count += 1

    def _wheel_step_bad(self, delta_m: float, dt: float) -> bool:
        if abs(delta_m) > self._max_delta:
            return True
        if dt <= 1e-6:
            return True
        return abs(delta_m / dt) > self._max_wheel_speed

    def _is_synchronized_reset(self, dsl: float, dsr: float) -> bool:
        if dsl == 0.0 or dsr == 0.0:
            return False
        if math.copysign(1.0, dsl) != math.copysign(1.0, dsr):
            return False

        abs_l = abs(dsl)
        abs_r = abs(dsr)
        larger = max(abs_l, abs_r)
        if larger <= 1e-9:
            return False

        delta_close = abs(abs_l - abs_r) <= self._sync_reset_delta_tol
        ratio_close = abs(abs_l - abs_r) / larger <= self._sync_reset_ratio_tol
        return delta_close or ratio_close

    def _select_stamp(self, msg: FootSideState):
        if self._stamp_source == 'foot_state':
            stamp = rclpy.time.Time.from_msg(msg.header.stamp)
        else:
            stamp = self.get_clock().now()

        if (self._last_pub_stamp is not None
                and stamp.nanoseconds <= self._last_pub_stamp.nanoseconds):
            if self._stamp_warn_count < 5:
                dt = (stamp - self._last_pub_stamp).nanoseconds * 1e-9
                self.get_logger().warning(
                    f'Wheel odom stamp adjusted to stay monotonic '
                    f'(source={self._stamp_source}, dt={dt:.6f}s)')
                self._stamp_warn_count += 1
            stamp = self._last_pub_stamp + Duration(nanoseconds=1)
        self._last_pub_stamp = stamp
        return stamp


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
