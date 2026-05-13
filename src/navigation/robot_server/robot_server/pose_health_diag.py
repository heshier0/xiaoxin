#!/usr/bin/env python3
import argparse
import math
import statistics
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


class PoseHealthDiag(Node):
    def __init__(self, args):
        super().__init__("pose_health_diag")
        self.args = args
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)

        self._last_pose = None
        self._tf_age_samples = []
        self._jump_samples = []
        self._speed_samples = []

        self.total_checks = 0
        self.stale_count = 0
        self.jump_count = 0
        self.lookup_fail_count = 0

    @staticmethod
    def _distance_xy(a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def _check_once(self):
        self.total_checks += 1
        now = time.time()
        try:
            if not self.tf_buffer.can_transform("map", "base_link", rclpy.time.Time()):
                self.lookup_fail_count += 1
                self.get_logger().warning("TF unavailable: map -> base_link")
                return

            tf = self.tf_buffer.lookup_transform(
                "map",
                "base_link",
                rclpy.time.Time(),
                timeout=Duration(seconds=0.1),
            )
            tf_stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
            tf_age = now - tf_stamp
            self._tf_age_samples.append(tf_age)

            x = tf.transform.translation.x
            y = tf.transform.translation.y

            if tf_age > self.args.tf_age_max:
                self.stale_count += 1
                self.get_logger().warning(f"Stale TF: age={tf_age:.3f}s pos=({x:.3f}, {y:.3f})")

            if self._last_pose is not None:
                last_x, last_y, last_t = self._last_pose
                dt = max(1e-3, now - last_t)
                jump = self._distance_xy((x, y), (last_x, last_y))
                speed = jump / dt
                self._jump_samples.append(jump)
                self._speed_samples.append(speed)
                if jump > self.args.jump_max and speed > self.args.speed_max:
                    self.jump_count += 1
                    self.get_logger().warning(
                        f"Pose jump: jump={jump:.3f}m speed={speed:.3f}m/s dt={dt:.3f}s"
                    )

            self._last_pose = (x, y, now)
        except Exception as exc:  # pylint: disable=broad-except
            self.lookup_fail_count += 1
            self.get_logger().warning(f"TF lookup exception: {exc}")

    @staticmethod
    def _fmt_stats(samples):
        if not samples:
            return "n=0"
        return (
            f"n={len(samples)} min={min(samples):.4f} "
            f"p50={statistics.median(samples):.4f} max={max(samples):.4f}"
        )

    def run(self):
        start = time.time()
        interval = 1.0 / max(1e-3, self.args.rate_hz)
        self.get_logger().info(
            f"Starting pose health diag for {self.args.duration_sec:.1f}s at {self.args.rate_hz:.1f}Hz"
        )
        while rclpy.ok() and (time.time() - start) < self.args.duration_sec:
            rclpy.spin_once(self, timeout_sec=0.05)
            self._check_once()
            time.sleep(interval)

        self.get_logger().info("=== Pose Health Summary ===")
        self.get_logger().info(f"total_checks={self.total_checks}")
        self.get_logger().info(
            "tf_lookup_failures="
            f"{self.lookup_fail_count} stale_tf_count={self.stale_count} jump_events={self.jump_count}"
        )
        self.get_logger().info(f"tf_age_stats: {self._fmt_stats(self._tf_age_samples)}")
        self.get_logger().info(f"jump_stats: {self._fmt_stats(self._jump_samples)}")
        self.get_logger().info(f"speed_stats: {self._fmt_stats(self._speed_samples)}")


def _parse_args():
    parser = argparse.ArgumentParser(description="Pose/TF health diagnostics")
    parser.add_argument("--duration-sec", type=float, default=60.0)
    parser.add_argument("--rate-hz", type=float, default=10.0)
    parser.add_argument("--tf-age-max", type=float, default=0.5)
    parser.add_argument("--jump-max", type=float, default=1.2)
    parser.add_argument("--speed-max", type=float, default=2.0)
    return parser.parse_args()


def main():
    args = _parse_args()
    rclpy.init()
    node = PoseHealthDiag(args)
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
