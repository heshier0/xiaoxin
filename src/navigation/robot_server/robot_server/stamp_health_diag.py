#!/usr/bin/env python3
import argparse
import statistics
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage


class StampHealthDiag(Node):
    def __init__(self, args):
        super().__init__('stamp_health_diag')
        self.args = args

        self.scan_ages = []
        self.imu_ages = []
        self.odom_ages = []
        self.tf_map_odom_ages = []
        self.tf_odom_base_ages = []

        self.scan_future = 0
        self.imu_future = 0
        self.odom_future = 0
        self.tf_map_odom_future = 0
        self.tf_odom_base_future = 0

        self.create_subscription(
            LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.create_subscription(
            Imu, '/imu/data_raw', self._on_imu, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, '/odom', self._on_odom, 50)
        self.create_subscription(
            TFMessage, '/tf', self._on_tf, 100)

    @staticmethod
    def _stamp_to_sec(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def _age(self, stamp):
        return time.time() - self._stamp_to_sec(stamp)

    @staticmethod
    def _summarize(samples):
        if not samples:
            return 'n=0'
        if len(samples) < 10:
            p90 = max(samples)
        else:
            p90 = statistics.quantiles(samples, n=10)[8]
        return (
            f'n={len(samples)} min={min(samples):.4f} '
            f'p50={statistics.median(samples):.4f} '
            f'p90={p90:.4f} max={max(samples):.4f}'
        )

    @staticmethod
    def _classify(samples):
        if not samples:
            return 'missing'
        p50 = statistics.median(samples)
        if p50 < -0.05:
            return 'future_stamp'
        if p50 > 0.5:
            return 'stale'
        return 'ok'

    def _on_scan(self, msg):
        age = self._age(msg.header.stamp)
        self.scan_ages.append(age)
        if age < 0:
            self.scan_future += 1

    def _on_imu(self, msg):
        age = self._age(msg.header.stamp)
        self.imu_ages.append(age)
        if age < 0:
            self.imu_future += 1

    def _on_odom(self, msg):
        age = self._age(msg.header.stamp)
        self.odom_ages.append(age)
        if age < 0:
            self.odom_future += 1

    def _on_tf(self, msg):
        for t in msg.transforms:
            age = self._age(t.header.stamp)
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                self.tf_map_odom_ages.append(age)
                if age < 0:
                    self.tf_map_odom_future += 1
            elif t.header.frame_id == 'odom' and t.child_frame_id == 'base_link':
                self.tf_odom_base_ages.append(age)
                if age < 0:
                    self.tf_odom_base_future += 1

    def run(self):
        start = time.time()
        self.get_logger().info(
            f'Start stamp health diag for {self.args.duration_sec:.1f}s')
        while rclpy.ok() and (time.time() - start) < self.args.duration_sec:
            rclpy.spin_once(self, timeout_sec=0.1)

        self.get_logger().info('=== Stamp Health Summary ===')
        self.get_logger().info(
            f'scan_age: {self._summarize(self.scan_ages)} future_count={self.scan_future} '
            f'class={self._classify(self.scan_ages)}')
        self.get_logger().info(
            f'imu_age: {self._summarize(self.imu_ages)} future_count={self.imu_future} '
            f'class={self._classify(self.imu_ages)}')
        self.get_logger().info(
            f'odom_age: {self._summarize(self.odom_ages)} future_count={self.odom_future} '
            f'class={self._classify(self.odom_ages)}')
        self.get_logger().info(
            'tf_map_odom_age: '
            f'{self._summarize(self.tf_map_odom_ages)} future_count={self.tf_map_odom_future} '
            f'class={self._classify(self.tf_map_odom_ages)}')
        self.get_logger().info(
            'tf_odom_base_age: '
            f'{self._summarize(self.tf_odom_base_ages)} future_count={self.tf_odom_base_future} '
            f'class={self._classify(self.tf_odom_base_ages)}')


def _parse_args():
    parser = argparse.ArgumentParser(description='ROS timestamp health diagnostics')
    parser.add_argument('--duration-sec', type=float, default=20.0)
    return parser.parse_args()


def main():
    args = _parse_args()
    rclpy.init()
    node = StampHealthDiag(args)
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
