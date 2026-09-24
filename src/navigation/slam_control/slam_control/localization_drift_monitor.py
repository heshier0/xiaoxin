#!/usr/bin/env python3
"""Runtime diagnostics for separating odometry error from local-SLAM drift.

The node intentionally does not influence localization or navigation.  It only
subscribes to the existing motion/localization streams and publishes one JSON
status topic plus event-oriented log messages.

Streams:
  /wheel_odom                         MCU actual wheel-speed odometry twist
  /odom                               EKF odom->base pose
  /imu/data_nav                       IMU yaw-rate used by Cartographer/EKF
  /cartographer/local_slam_pose       raw local-SLAM pose, before pose graph
  /cartographer_pose                  direct Cartographer map->tracking pose
  /cartographer/map_to_published_pose true map->published (map->odom here)

The important comparison is the relative motion over the same rolling window:
raw local SLAM vs EKF odometry.  This makes a long-corridor scan-matching slide
visible even when a later pose-graph optimization pulls the robot back.
"""

from collections import deque
import json
import math
import statistics
import time
from typing import Deque, Dict, Optional, Tuple

import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


BUILD_ID = "xiaoxin-driftfix-20260924-noqr-r3.3-dock-deterministic"


def _normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _yaw_from_quaternion(q) -> float:
    # Planar yaw from quaternion, robust to small roll/pitch.
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def _pose_from_odom(msg: Odometry) -> Tuple[float, float, float]:
    p = msg.pose.pose.position
    return float(p.x), float(p.y), _yaw_from_quaternion(msg.pose.pose.orientation)


def _relative_pose(start, end) -> Tuple[float, float, float]:
    """Return end relative to start, expressed in start's body axes."""
    sx, sy, syaw = start
    ex, ey, eyaw = end
    dx = ex - sx
    dy = ey - sy
    c = math.cos(syaw)
    s = math.sin(syaw)
    return (
        c * dx + s * dy,
        -s * dx + c * dy,
        _normalize_angle(eyaw - syaw),
    )


def _pose_compose(a, b) -> Tuple[float, float, float]:
    """Compose planar transforms a*b."""
    ax, ay, ayaw = a
    bx, by, byaw = b
    c = math.cos(ayaw)
    s = math.sin(ayaw)
    return (
        ax + c * bx - s * by,
        ay + s * bx + c * by,
        _normalize_angle(ayaw + byaw),
    )


def _pose_step(a, b) -> Tuple[float, float]:
    rel = _relative_pose(a, b)
    return math.hypot(rel[0], rel[1]), abs(rel[2])


def _stamp_sec(msg, fallback_sec: float) -> float:
    stamp = msg.header.stamp
    sec = float(stamp.sec) + float(stamp.nanosec) * 1e-9
    return sec if sec > 0.0 else fallback_sec


class LocalizationDriftMonitor(Node):
    def __init__(self):
        super().__init__('localization_drift_monitor')

        self.declare_parameter('wheel_odom_topic', '/wheel_odom')
        self.declare_parameter('ekf_odom_topic', '/odom')
        self.declare_parameter('imu_topic', '/imu/data_nav')
        self.declare_parameter(
            'local_slam_pose_topic', '/cartographer/local_slam_pose')
        self.declare_parameter('cartographer_pose_topic', '/cartographer_pose')
        self.declare_parameter(
            'map_to_odom_topic', '/cartographer/map_to_published_pose')
        self.declare_parameter(
            'diagnostics_topic', '/localization_drift_diagnostics')
        self.declare_parameter(
            'event_topic', '/localization_drift_event')
        self.declare_parameter('diagnostic_period_sec', 1.0)
        self.declare_parameter('window_sec', 5.0)
        self.declare_parameter('max_stream_age_sec', 0.6)
        self.declare_parameter('min_motion_m', 0.20)
        self.declare_parameter('global_correction_warn_m', 0.10)
        self.declare_parameter('global_correction_critical_m', 0.20)
        self.declare_parameter('global_correction_warn_yaw_rad', 0.06)
        self.declare_parameter('local_vs_odom_warn_m', 0.10)
        self.declare_parameter('local_vs_odom_warn_ratio', 0.08)
        self.declare_parameter('local_vs_odom_warn_yaw_rad', 0.08)
        self.declare_parameter('wheel_vs_odom_warn_ratio', 0.06)
        self.declare_parameter('imu_vs_odom_warn_yaw_rad', 0.08)
        self.declare_parameter('event_log_throttle_sec', 2.0)
        self.declare_parameter('history_sec', 30.0)
        self.declare_parameter('scale_history_size', 30)
        self.declare_parameter('scale_min_samples', 6)
        self.declare_parameter('scale_stddev_max', 0.025)

        gp = self.get_parameter
        self._window = float(gp('window_sec').value)
        self._max_age = float(gp('max_stream_age_sec').value)
        self._min_motion = float(gp('min_motion_m').value)
        self._global_warn = float(gp('global_correction_warn_m').value)
        self._global_critical = float(gp('global_correction_critical_m').value)
        self._global_yaw_warn = float(gp('global_correction_warn_yaw_rad').value)
        self._local_odom_warn = float(gp('local_vs_odom_warn_m').value)
        self._local_odom_ratio_warn = float(gp('local_vs_odom_warn_ratio').value)
        self._local_odom_yaw_warn = float(gp('local_vs_odom_warn_yaw_rad').value)
        self._wheel_odom_ratio_warn = float(gp('wheel_vs_odom_warn_ratio').value)
        self._imu_odom_yaw_warn = float(gp('imu_vs_odom_warn_yaw_rad').value)
        self._event_throttle = float(gp('event_log_throttle_sec').value)
        self._history_sec = max(self._window + 2.0, float(gp('history_sec').value))
        self._scale_min_samples = max(3, int(gp('scale_min_samples').value))
        self._scale_stddev_max = max(0.001, float(gp('scale_stddev_max').value))
        scale_history_size = max(self._scale_min_samples, int(
            gp('scale_history_size').value))

        self._local: Deque[Tuple[float, Tuple[float, float, float], str]] = deque()
        self._odom: Deque[Tuple[float, Tuple[float, float, float]]] = deque()
        self._map_odom: Deque[Tuple[float, Tuple[float, float, float]]] = deque()
        self._cartographer_pose: Deque[Tuple[float, Tuple[float, float, float]]] = deque()
        self._wheel_integral: Deque[Tuple[float, float, float]] = deque()
        self._imu_integral: Deque[Tuple[float, float]] = deque()

        self._wheel_abs_total = 0.0
        self._wheel_signed_total = 0.0
        self._last_wheel_t: Optional[float] = None
        self._last_wheel_vx = 0.0
        self._imu_yaw_total = 0.0
        self._last_imu_t: Optional[float] = None
        self._last_imu_wz = 0.0
        self._last_map_odom = None
        self._last_map_odom_t: Optional[float] = None
        self._last_local_frame: Optional[str] = None
        self._last_event_time: Dict[str, float] = {}
        self._event_counts: Dict[str, int] = {}
        self._last_global_step_m = 0.0
        self._last_global_step_yaw = 0.0
        self._last_global_step_dt = 0.0
        self._last_global_step_time: Optional[float] = None
        self._pending_global_events: Deque[Dict] = deque(maxlen=20)
        self._scale_samples: Deque[float] = deque(maxlen=scale_history_size)

        self._pub = self.create_publisher(
            String, str(gp('diagnostics_topic').value), 10)
        self._event_pub = self.create_publisher(
            String, str(gp('event_topic').value), 10)
        self.create_subscription(
            Odometry, str(gp('wheel_odom_topic').value),
            self._on_wheel, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, str(gp('ekf_odom_topic').value),
            self._on_odom, qos_profile_sensor_data)
        self.create_subscription(
            Imu, str(gp('imu_topic').value),
            self._on_imu, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, str(gp('local_slam_pose_topic').value),
            self._on_local_slam, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, str(gp('cartographer_pose_topic').value),
            self._on_cartographer_pose, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, str(gp('map_to_odom_topic').value),
            self._on_map_odom, qos_profile_sensor_data)

        period = max(0.2, float(gp('diagnostic_period_sec').value))
        self.create_timer(period, self._publish_diagnostics)
        self.get_logger().info(
            f'Localization drift monitor {BUILD_ID}: window={self._window:.1f}s, '
            f'global_warn={self._global_warn:.2f}m, '
            f'local_vs_odom_warn={self._local_odom_warn:.2f}m, '
            f'event_context={self._window:.1f}s, route_agnostic=true')

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _trim(self, now: float):
        cutoff = now - self._history_sec
        for q in (self._local, self._odom, self._map_odom, self._cartographer_pose,
                  self._wheel_integral, self._imu_integral):
            while q and q[0][0] < cutoff:
                q.popleft()

    def _on_local_slam(self, msg: Odometry):
        now = self._now_sec()
        t = _stamp_sec(msg, now)
        frame = msg.header.frame_id or 'cartographer_local_unknown'
        if self._last_local_frame is not None and frame != self._last_local_frame:
            self.get_logger().warning(
                f'LOCALIZATION_TRAJECTORY_RESET old={self._last_local_frame} new={frame}; '
                'resetting local-SLAM comparison baseline')
            self._local.clear()
            self._scale_samples.clear()
            self._pending_global_events.clear()
        self._last_local_frame = frame
        self._local.append((t, _pose_from_odom(msg), frame))
        self._trim(now)

    def _on_odom(self, msg: Odometry):
        now = self._now_sec()
        self._odom.append((_stamp_sec(msg, now), _pose_from_odom(msg)))
        self._trim(now)

    def _on_wheel(self, msg: Odometry):
        now = self._now_sec()
        t = _stamp_sec(msg, now)
        vx = float(msg.twist.twist.linear.x)
        if self._last_wheel_t is not None:
            dt = t - self._last_wheel_t
            if 0.0 < dt < 0.5:
                # Trapezoidal integration of the MCU actual wheel-speed estimate.
                self._wheel_signed_total += 0.5 * (self._last_wheel_vx + vx) * dt
                self._wheel_abs_total += 0.5 * (
                    abs(self._last_wheel_vx) + abs(vx)) * dt
        self._last_wheel_t = t
        self._last_wheel_vx = vx
        self._wheel_integral.append(
            (t, self._wheel_abs_total, self._wheel_signed_total))
        self._trim(now)

    def _on_imu(self, msg: Imu):
        now = self._now_sec()
        t = _stamp_sec(msg, now)
        wz = float(msg.angular_velocity.z)
        if math.isfinite(wz) and self._last_imu_t is not None:
            dt = t - self._last_imu_t
            if 0.0 < dt < 0.2:
                self._imu_yaw_total += 0.5 * (self._last_imu_wz + wz) * dt
        self._last_imu_t = t
        self._last_imu_wz = wz if math.isfinite(wz) else 0.0
        self._imu_integral.append((t, self._imu_yaw_total))
        self._trim(now)

    def _on_cartographer_pose(self, msg: Odometry):
        now = self._now_sec()
        self._cartographer_pose.append(
            (_stamp_sec(msg, now), _pose_from_odom(msg)))
        self._trim(now)

    def _on_map_odom(self, msg: Odometry):
        now = self._now_sec()
        t = _stamp_sec(msg, now)
        pose = _pose_from_odom(msg)
        if self._last_map_odom is not None and self._last_map_odom_t is not None:
            dt = t - self._last_map_odom_t
            if 0.0 < dt < 1.0:
                trans, yaw = _pose_step(self._last_map_odom, pose)
                self._last_global_step_m = trans
                self._last_global_step_yaw = yaw
                self._last_global_step_dt = dt
                self._last_global_step_time = t
                if trans >= self._global_warn or yaw >= self._global_yaw_warn:
                    level = ('GLOBAL_CORRECTION_CRITICAL'
                             if trans >= self._global_critical
                             else 'GLOBAL_CORRECTION_WARN')
                    event = {
                        'classification': level,
                        'stamp': t,
                        'step_m': trans,
                        'step_yaw_rad': yaw,
                        'dt_sec': dt,
                    }
                    self._pending_global_events.append(event)
                    self._event(
                        level,
                        f'map->odom step={trans:.3f}m/{yaw:.3f}rad '
                        f'dt={dt:.3f}s')
        self._last_map_odom = pose
        self._last_map_odom_t = t
        self._map_odom.append((t, pose))
        self._trim(now)

    @staticmethod
    def _at_or_before(queue, target: float):
        candidate = None
        for sample in queue:
            if sample[0] <= target:
                candidate = sample
            else:
                break
        return candidate if candidate is not None else (queue[0] if queue else None)

    @staticmethod
    def _path_length(queue, start_t: float) -> float:
        samples = [s for s in queue if s[0] >= start_t]
        if len(samples) < 2:
            return 0.0
        total = 0.0
        prev = samples[0][1]
        for sample in samples[1:]:
            pose = sample[1]
            total += math.hypot(pose[0] - prev[0], pose[1] - prev[1])
            prev = pose
        return total

    def _relative_window(self, queue, now: float):
        if len(queue) < 2:
            return None
        end = queue[-1]
        if now - end[0] > self._max_age:
            return None
        start = self._at_or_before(queue, end[0] - self._window)
        if start is None or end[0] - start[0] < min(1.0, 0.5 * self._window):
            return None
        return start, end, _relative_pose(start[1], end[1])

    def _integral_delta(self, queue, now: float, index: int):
        if len(queue) < 2 or now - queue[-1][0] > self._max_age:
            return None
        end = queue[-1]
        start = self._at_or_before(queue, end[0] - self._window)
        if start is None:
            return None
        return end[index] - start[index]

    def _map_base_pose(self):
        now = self._now_sec()
        if self._cartographer_pose and now - self._cartographer_pose[-1][0] <= self._max_age:
            return self._cartographer_pose[-1][1]
        if not self._map_odom or not self._odom:
            return None
        if abs(self._map_odom[-1][0] - self._odom[-1][0]) > self._max_age:
            return None
        return _pose_compose(self._map_odom[-1][1], self._odom[-1][1])

    def _event(self, key: str, detail: str):
        now = time.monotonic()
        self._event_counts[key] = self._event_counts.get(key, 0) + 1
        last = self._last_event_time.get(key, -1e9)
        if now - last < self._event_throttle:
            return
        self._last_event_time[key] = now
        self.get_logger().warning(
            f'DRIFT_EVENT {key} count={self._event_counts[key]} {detail}')

    def _publish_diagnostics(self):
        now = self._now_sec()
        self._trim(now)
        local = self._relative_window(self._local, now)
        odom = self._relative_window(self._odom, now)
        map_odom = self._relative_window(self._map_odom, now)
        wheel_path = self._integral_delta(self._wheel_integral, now, 1)
        wheel_signed = self._integral_delta(self._wheel_integral, now, 2)
        imu_yaw = self._integral_delta(self._imu_integral, now, 1)
        status = {
            'build_id': BUILD_ID,
            'stamp': now,
            'window_sec': self._window,
            'stream_age_sec': {},
            'events': dict(self._event_counts),
        }
        for name, q in (
                ('local_slam', self._local), ('odom', self._odom),
                ('map_odom', self._map_odom), ('cartographer_pose', self._cartographer_pose),
                ('wheel', self._wheel_integral),
                ('imu', self._imu_integral)):
            status['stream_age_sec'][name] = (
                round(max(0.0, now - q[-1][0]), 4) if q else None)

        classifications = []
        odom_path = None
        if odom is not None:
            o_start, o_end, o_rel = odom
            odom_path = self._path_length(self._odom, o_start[0])
            status['odom_motion'] = {
                'forward_m': round(o_rel[0], 4),
                'lateral_m': round(o_rel[1], 4),
                'yaw_rad': round(o_rel[2], 5),
                'path_m': round(odom_path, 4),
            }

        if local is not None:
            l_start, _, l_rel = local
            local_path = self._path_length(self._local, l_start[0])
            status['local_slam_motion'] = {
                'forward_m': round(l_rel[0], 4),
                'lateral_m': round(l_rel[1], 4),
                'yaw_rad': round(l_rel[2], 5),
                'path_m': round(local_path, 4),
                'trajectory_frame': self._local[-1][2],
            }
        else:
            l_rel = None
            local_path = None

        wheel_ratio_error = None
        if wheel_path is not None and odom_path is not None:
            denom = max(self._min_motion, odom_path)
            wheel_ratio_error = abs(wheel_path - odom_path) / denom
            status['wheel_vs_odom'] = {
                'wheel_path_m': round(wheel_path, 4),
                'wheel_signed_m': round(wheel_signed or 0.0, 4),
                'odom_path_m': round(odom_path, 4),
                'ratio_error': round(wheel_ratio_error, 4),
            }
            if odom_path >= self._min_motion and wheel_ratio_error >= self._wheel_odom_ratio_warn:
                classifications.append('WHEEL_EKF_PATH_MISMATCH')
                self._event(
                    'WHEEL_EKF_PATH_MISMATCH',
                    f'window={self._window:.1f}s wheel={wheel_path:.3f}m '
                    f'odom={odom_path:.3f}m ratio_err={wheel_ratio_error:.3f}')

        if l_rel is not None and odom is not None:
            o_rel = odom[2]
            dx = l_rel[0] - o_rel[0]
            dy = l_rel[1] - o_rel[1]
            trans_residual = math.hypot(dx, dy)
            yaw_residual = abs(_normalize_angle(l_rel[2] - o_rel[2]))
            motion = max(self._min_motion, math.hypot(o_rel[0], o_rel[1]))
            residual_ratio = trans_residual / motion
            status['local_vs_odom'] = {
                'dx_residual_m': round(dx, 4),
                'dy_residual_m': round(dy, 4),
                'trans_residual_m': round(trans_residual, 4),
                'yaw_residual_rad': round(yaw_residual, 5),
                'trans_residual_ratio': round(residual_ratio, 4),
            }
            local_bad = (
                trans_residual >= self._local_odom_warn and
                residual_ratio >= self._local_odom_ratio_warn)
            yaw_bad = yaw_residual >= self._local_odom_yaw_warn
            if local_bad or yaw_bad:
                if (wheel_ratio_error is not None and
                        wheel_ratio_error >= self._wheel_odom_ratio_warn):
                    label = 'ODOM_CHAIN_SUSPECT'
                else:
                    label = 'LOCAL_SLAM_VS_ODOM_DIVERGENCE'
                classifications.append(label)
                self._event(
                    label,
                    f'window={self._window:.1f}s trans={trans_residual:.3f}m '
                    f'ratio={residual_ratio:.3f} yaw={yaw_residual:.3f}rad')

        if imu_yaw is not None and odom is not None:
            odom_yaw = odom[2][2]
            imu_odom_yaw = abs(_normalize_angle(imu_yaw - odom_yaw))
            status['imu_vs_odom'] = {
                'imu_integrated_yaw_rad': round(imu_yaw, 5),
                'odom_yaw_rad': round(odom_yaw, 5),
                'residual_rad': round(imu_odom_yaw, 5),
            }
            if imu_odom_yaw >= self._imu_odom_yaw_warn:
                classifications.append('IMU_ODOM_YAW_MISMATCH')
                self._event(
                    'IMU_ODOM_YAW_MISMATCH',
                    f'window={self._window:.1f}s residual={imu_odom_yaw:.3f}rad')

        map_delta = None
        if map_odom is not None:
            map_rel = map_odom[2]
            map_delta = math.hypot(map_rel[0], map_rel[1])
            status['map_to_odom'] = {
                'window_delta_m': round(map_delta, 4),
                'window_delta_yaw_rad': round(abs(map_rel[2]), 5),
                'last_step_m': round(self._last_global_step_m, 4),
                'last_step_yaw_rad': round(self._last_global_step_yaw, 5),
                'last_step_dt_sec': round(self._last_global_step_dt, 4),
            }
            if map_delta >= self._global_warn:
                classifications.append('MAP_ODOM_CORRECTION_ACCUMULATING')

        # Straight-segment scale estimate. It is diagnostic only. A stable
        # local-SLAM / odom ratio can indicate wheel-radius or drivetrain scale
        # error, but it is never auto-applied because scan matching can also be
        # biased in geometrically weak environments.
        if l_rel is not None and odom is not None:
            o_rel = odom[2]
            straight = (
                abs(o_rel[2]) <= 0.12 and abs(l_rel[2]) <= 0.12 and
                abs(o_rel[1]) <= 0.12 and abs(o_rel[0]) >= 0.40)
            stable_global = map_delta is None or map_delta <= 0.05
            if straight and stable_global:
                scale = l_rel[0] / o_rel[0] if abs(o_rel[0]) > 1e-6 else None
                if scale is not None and math.isfinite(scale):
                    status['straight_scale_estimate'] = {
                        'local_forward_m': round(l_rel[0], 4),
                        'odom_forward_m': round(o_rel[0], 4),
                        'local_over_odom': round(scale, 5),
                        'deviation_pct': round((scale - 1.0) * 100.0, 3),
                    }
                    if 0.70 <= scale <= 1.30:
                        self._scale_samples.append(scale)
                    if 0.70 <= scale <= 1.30 and abs(scale - 1.0) >= 0.03:
                        classifications.append('ODOM_SCALE_CANDIDATE')
                        self._event(
                            'ODOM_SCALE_CANDIDATE',
                            f'local/odom straight scale={scale:.4f} '
                            f'({(scale - 1.0) * 100.0:+.2f}%)')

        if len(self._scale_samples) >= self._scale_min_samples:
            scale_median = statistics.median(self._scale_samples)
            scale_stddev = statistics.pstdev(self._scale_samples)
            status['straight_scale_history'] = {
                'samples': len(self._scale_samples),
                'median': round(scale_median, 5),
                'stddev': round(scale_stddev, 5),
                'deviation_pct': round((scale_median - 1.0) * 100.0, 3),
            }
            if (abs(scale_median - 1.0) >= 0.03 and
                    scale_stddev <= self._scale_stddev_max):
                classifications.append('ODOM_SCALE_PERSISTENT_CANDIDATE')
                self._event(
                    'ODOM_SCALE_PERSISTENT_CANDIDATE',
                    f'median={scale_median:.4f} stddev={scale_stddev:.4f} '
                    f'samples={len(self._scale_samples)}; diagnostic_only=true')

        if self._cartographer_pose and self._map_odom and self._odom:
            if (abs(self._map_odom[-1][0] - self._odom[-1][0]) <= self._max_age and
                    abs(self._cartographer_pose[-1][0] - self._odom[-1][0]) <= self._max_age):
                composed = _pose_compose(self._map_odom[-1][1], self._odom[-1][1])
                direct = self._cartographer_pose[-1][1]
                consistency_m, consistency_yaw = _pose_step(composed, direct)
                status['cartographer_tf_consistency'] = {
                    'trans_residual_m': round(consistency_m, 4),
                    'yaw_residual_rad': round(consistency_yaw, 5),
                }
                if consistency_m > 0.08 or consistency_yaw > 0.05:
                    classifications.append('CARTOGRAPHER_TF_INCONSISTENCY')
                    self._event(
                        'CARTOGRAPHER_TF_INCONSISTENCY',
                        f'composed map->odom->base vs direct SLAM: '
                        f'{consistency_m:.3f}m/{consistency_yaw:.3f}rad')

        map_base = self._map_base_pose()
        if map_base is not None:
            status['map_base_pose'] = {
                'x': round(map_base[0], 4),
                'y': round(map_base[1], 4),
                'yaw': round(map_base[2], 5),
            }

        if self._last_global_step_time is not None:
            global_event_age = max(0.0, now - self._last_global_step_time)
            status['last_global_correction_age_sec'] = round(global_event_age, 4)
            if global_event_age <= max(2.0, 2.0 * self._last_global_step_dt):
                if self._last_global_step_m >= self._global_critical:
                    classifications.append('GLOBAL_CORRECTION_CRITICAL')
                elif (self._last_global_step_m >= self._global_warn or
                      self._last_global_step_yaw >= self._global_yaw_warn):
                    classifications.append('GLOBAL_CORRECTION_WARN')

        status['classification'] = sorted(set(classifications)) or ['OK']
        critical_labels = {
            'GLOBAL_CORRECTION_CRITICAL',
            'CARTOGRAPHER_TF_INCONSISTENCY',
        }
        if any(label in critical_labels for label in status['classification']):
            status['pose_health'] = 'CRITICAL'
        elif status['classification'] == ['OK']:
            status['pose_health'] = 'GOOD'
        else:
            status['pose_health'] = 'DEGRADED'
        # A global correction is the moment when retrospective context is most
        # useful. Publish one compact snapshot containing the preceding rolling
        # window so field logs can tell whether wheel/EKF or raw local SLAM
        # diverged first. This remains diagnostic-only and never feeds control.
        while self._pending_global_events:
            event = self._pending_global_events.popleft()
            snapshot = {
                'build_id': BUILD_ID,
                'event': event,
                'context_window_sec': self._window,
                'pose_health': status['pose_health'],
                'classification': status['classification'],
            }
            for key in (
                    'wheel_vs_odom', 'odom_motion', 'local_slam_motion',
                    'local_vs_odom', 'imu_vs_odom', 'map_to_odom',
                    'straight_scale_estimate', 'straight_scale_history'):
                if key in status:
                    snapshot[key] = status[key]
            event_msg = String()
            event_msg.data = json.dumps(
                snapshot, ensure_ascii=False, separators=(',', ':'))
            self._event_pub.publish(event_msg)
            self.get_logger().warning(
                'DRIFT_SNAPSHOT ' + json.dumps(
                    snapshot, ensure_ascii=False, separators=(',', ':')))

        msg = String()
        msg.data = json.dumps(status, ensure_ascii=False, separators=(',', ':'))
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationDriftMonitor()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
