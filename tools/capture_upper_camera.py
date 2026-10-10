#!/usr/bin/env python3
"""采集上相机 RGB-D 图片和同一时刻 TF，保存为一次测试数据。"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import tf2_geometry_msgs
from cv_bridge import CvBridge
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener

del tf2_geometry_msgs


class UpperCameraCapture(Node):
    """等待一组同步图像，并保存对应的相机内参和地图 TF"""

    def __init__(self, args):
        super().__init__('upper_camera_capture')
        self.output_dir = Path(args.output_dir)
        self.camera_frame = args.camera_frame
        self.max_sync_sec = args.max_sync_sec
        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.color = None
        self.depth = None
        self.camera_info = None
        self.create_subscription(Image, args.color_topic, self._on_color, 1)
        self.create_subscription(Image, args.depth_topic, self._on_depth, 1)
        self.create_subscription(
            CameraInfo, args.camera_info_topic, self._on_camera_info, 1)

    def _on_color(self, message):
        self.color = message

    def _on_depth(self, message):
        self.depth = message

    def _on_camera_info(self, message):
        self.camera_info = message

    @staticmethod
    def _stamp_seconds(message):
        stamp = message.header.stamp
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def _ready(self):
        if not all((self.color, self.depth, self.camera_info)):
            return False
        if abs(self._stamp_seconds(self.color) -
               self._stamp_seconds(self.depth)) > self.max_sync_sec:
            return False
        if (self.color.width != self.depth.width or
                self.color.height != self.depth.height):
            raise ValueError('RGB 和深度图尺寸不一致')
        return True

    @staticmethod
    def _transform_json(transform):
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        return {
            'translation': {
                'x': translation.x, 'y': translation.y, 'z': translation.z},
            'rotation': {
                'x': rotation.x, 'y': rotation.y,
                'z': rotation.z, 'w': rotation.w},
        }

    def capture(self):
        """保存 RGB、16UC1 深度图和拍照时刻元数据。"""
        if not self._ready():
            raise ValueError('尚未收到同步的上相机 RGB-D 图像')
        stamp = self.depth.header.stamp
        source_frame = self.camera_frame or self.depth.header.frame_id
        if not source_frame:
            raise ValueError('深度图没有 frame_id，请使用 --camera-frame 指定')
        camera_tf = self.tf_buffer.lookup_transform(
            'map', source_frame, stamp, timeout=Duration(seconds=1.0))
        base_tf = self.tf_buffer.lookup_transform(
            'map', 'base_link', stamp, timeout=Duration(seconds=1.0))
        color = self.bridge.imgmsg_to_cv2(
            self.color, desired_encoding='bgr8')
        depth = np.asarray(self.bridge.imgmsg_to_cv2(
            self.depth, desired_encoding='passthrough'))
        if depth.ndim != 2:
            raise ValueError('深度图必须是单通道图像')
        if depth.dtype == np.uint16:
            depth_mm = depth
        elif np.issubdtype(depth.dtype, np.floating):
            depth_mm = np.clip(depth * 1000.0, 0, 65535).astype(np.uint16)
        else:
            raise ValueError('深度图必须是 16UC1 或浮点米制图像')
        self.output_dir.mkdir(parents=True, exist_ok=True)
        color_path = self.output_dir / 'color.png'
        depth_path = self.output_dir / 'aligned_depth.png'
        metadata_path = self.output_dir / 'metadata.json'
        if not cv2.imwrite(str(color_path), color):
            raise OSError(f'无法保存 {color_path}')
        if not cv2.imwrite(str(depth_path), depth_mm):
            raise OSError(f'无法保存 {depth_path}')
        timestamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        metadata = {
            'request_id': f'upper_{timestamp_ns}',
            'timestamp_ns': timestamp_ns,
            'color_file': color_path.name,
            'depth_file': depth_path.name,
            'depth_encoding': '16UC1',
            'depth_scale': 0.001,
            'camera_frame': source_frame,
            'camera_intrinsics': {
                'fx': self.camera_info.k[0], 'fy': self.camera_info.k[4],
                'cx': self.camera_info.k[2], 'cy': self.camera_info.k[5]},
            'map_to_camera': self._transform_json(camera_tf),
            'map_to_base': self._transform_json(base_tf),
        }
        metadata_path.write_text(
            json.dumps(metadata, ensure_ascii=False, indent=2) + '\n',
            encoding='utf-8')
        return {
            'status': 'success',
            'output_dir': str(self.output_dir),
            'color': str(color_path),
            'depth': str(depth_path),
            'metadata': str(metadata_path),
            'timestamp_ns': timestamp_ns,
        }


def _arguments():
    parser = argparse.ArgumentParser(description='保存上相机 RGB-D 和同一时刻 TF')
    parser.add_argument('--output-dir', required=True, help='输出目录')
    parser.add_argument(
        '--color-topic', default='/camera_upper/camera_upper/color/image_raw')
    parser.add_argument(
        '--depth-topic',
        default='/camera_upper/camera_upper/aligned_depth_to_color/image_raw')
    parser.add_argument(
        '--camera-info-topic',
        default='/camera_upper/camera_upper/color/camera_info')
    parser.add_argument(
        '--camera-frame', default='camera_upper_color_optical_frame',
        help='对齐深度对应的彩色光学坐标系')
    parser.add_argument('--max-sync-sec', type=float, default=0.15)
    parser.add_argument('--wait-sec', type=float, default=15.0)
    return parser.parse_args()


def main():
    args = _arguments()
    rclpy.init(args=None)
    node = UpperCameraCapture(args)
    deadline = time.monotonic() + args.wait_sec
    last_error = None
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if not node._ready():
                continue
            try:
                print(json.dumps(node.capture(), ensure_ascii=False))
                return 0
            except TransformException as error:
                # 相机图像可能早于静态 TF 到达，继续等待 TF。
                last_error = str(error)
                rclpy.spin_once(node, timeout_sec=0.1)
        print(json.dumps({
            'status': 'error',
            'error': last_error or f'等待图像超时（{args.wait_sec}秒）',
        }, ensure_ascii=False))
        return 2
    except (ValueError, OSError, TransformException) as error:
        print(json.dumps({
            'status': 'error', 'error': str(error)}, ensure_ascii=False))
        return 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
