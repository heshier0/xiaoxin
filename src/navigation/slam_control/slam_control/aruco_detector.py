#!/usr/bin/env python3

import json
import math
import time
from collections import Counter

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32, String
from tf2_ros import Buffer, TransformException, TransformListener


def quaternion_matrix(x, y, z, w):
    """把单位四元数转换为三维旋转矩阵。"""
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        return np.eye(3, dtype=np.float64)
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),
         2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z),
         2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w),
         1.0 - 2.0 * (x * x + y * y)],
    ], dtype=np.float64)


def matrix_quaternion(matrix):
    """把三维旋转矩阵转换为 ROS 使用的 x/y/z/w 四元数。"""
    m = np.asarray(matrix, dtype=np.float64)
    trace = float(np.trace(m))
    if trace > 0.0:
        scale = math.sqrt(trace + 1.0) * 2.0
        return np.array([
            (m[2, 1] - m[1, 2]) / scale,
            (m[0, 2] - m[2, 0]) / scale,
            (m[1, 0] - m[0, 1]) / scale,
            0.25 * scale,
        ])
    axis = int(np.argmax(np.diag(m)))
    if axis == 0:
        scale = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        quaternion = np.array([
            0.25 * scale,
            (m[0, 1] + m[1, 0]) / scale,
            (m[0, 2] + m[2, 0]) / scale,
            (m[2, 1] - m[1, 2]) / scale,
        ])
    elif axis == 1:
        scale = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        quaternion = np.array([
            (m[0, 1] + m[1, 0]) / scale,
            0.25 * scale,
            (m[1, 2] + m[2, 1]) / scale,
            (m[0, 2] - m[2, 0]) / scale,
        ])
    else:
        scale = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        quaternion = np.array([
            (m[0, 2] + m[2, 0]) / scale,
            (m[1, 2] + m[2, 1]) / scale,
            0.25 * scale,
            (m[1, 0] - m[0, 1]) / scale,
        ])
    return quaternion / np.linalg.norm(quaternion)


def transform_marker_pose(rotation, translation, transform):
    """应用 camera optical frame 到 base_link 的刚体变换。"""
    tf_q = transform.rotation
    base_from_camera = quaternion_matrix(tf_q.x, tf_q.y, tf_q.z, tf_q.w)
    tf_t = transform.translation
    base_translation = np.array([tf_t.x, tf_t.y, tf_t.z], dtype=np.float64)
    marker_translation = base_from_camera @ np.asarray(translation).reshape(3) + base_translation
    marker_rotation = base_from_camera @ np.asarray(rotation).reshape(3, 3)
    return marker_rotation, marker_translation


def correct_optical_rotation(rotation, translation, degrees):
    """补偿相机驱动对图像做的绕光轴旋转。"""
    angle = math.radians(float(degrees))
    cosine = math.cos(angle)
    sine = math.sin(angle)
    correction = np.array([
        [cosine, -sine, 0.0],
        [sine, cosine, 0.0],
        [0.0, 0.0, 1.0],
    ], dtype=np.float64)
    return (
        correction @ np.asarray(rotation).reshape(3, 3),
        correction @ np.asarray(translation).reshape(3),
    )


class ArucoDetector(Node):
    """检测指定 ArUco 码并把位姿发布到 base_link。"""

    def __init__(self):
        super().__init__('aruco_detector')
        defaults = {
            'image_topic': '/camera_lower/camera_lower/color/image_raw',
            'camera_info_topic': '/camera_lower/camera_lower/color/camera_info',
            'pose_topic': '/docking/marker_pose',
            'base_frame': 'base_link',
            'marker_id': 3,
            'marker_size_m': 0.12,
            'dictionary': 'DICT_APRILTAG_36H11',
            'max_reprojection_error_px': 2.5,
            'min_marker_side_px': 28.0,
            'tf_timeout_sec': 0.08,
            'detect_while_idle': False,
            'optical_rotation_correction_degrees': 0.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)

        self.marker_id = int(self.get_parameter('marker_id').value)
        self.marker_size = float(self.get_parameter('marker_size_m').value)
        self.max_reprojection_error = float(
            self.get_parameter('max_reprojection_error_px').value)
        self.min_marker_side = float(self.get_parameter('min_marker_side_px').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.optical_rotation_correction = float(
            self.get_parameter('optical_rotation_correction_degrees').value)
        self.tf_timeout = Duration(
            seconds=float(self.get_parameter('tf_timeout_sec').value))
        if self.marker_size <= 0.0:
            raise ValueError('marker_size_m must be positive')

        dictionary_name = str(self.get_parameter('dictionary').value)
        dictionary_id = getattr(cv2.aruco, dictionary_name, None)
        if dictionary_id is None:
            raise ValueError('Unsupported ArUco dictionary: %s' % dictionary_name)
        dictionary_getter = getattr(
            cv2.aruco, 'getPredefinedDictionary', None)
        if dictionary_getter is None:
            dictionary_getter = cv2.aruco.Dictionary_get
        self.dictionary = dictionary_getter(dictionary_id)
        if hasattr(cv2.aruco, 'DetectorParameters_create'):
            self.detector_parameters = cv2.aruco.DetectorParameters_create()
        else:
            self.detector_parameters = cv2.aruco.DetectorParameters()
        self.detector = (cv2.aruco.ArucoDetector(self.dictionary, self.detector_parameters)
                         if hasattr(cv2.aruco, 'ArucoDetector') else None)

        self.bridge = CvBridge()
        self.camera_matrix = None
        self.distortion = None
        self.camera_frame = None
        self.tf_buffer = Buffer()
        self.tf_listener = None
        self.detection_enabled = False
        self.image_topic = str(self.get_parameter('image_topic').value)
        self.camera_info_topic = str(
            self.get_parameter('camera_info_topic').value)
        self.image_subscription = None
        self.camera_info_subscription = None
        self.pose_pub = self.create_publisher(
            PoseStamped, str(self.get_parameter('pose_topic').value), 10)
        self.error_pub = self.create_publisher(
            Float32, '/docking/aruco_reprojection_error', 10)
        self.status_pub = self.create_publisher(String, '/docking/perception_status', 10)
        self.frames_received = 0
        self.frames_accepted = 0
        self.rejections = Counter()
        self.last_image_age = None
        self.last_input_time = None
        self.last_detection_time = None
        self.create_timer(1.0, self._publish_status)
        self.create_subscription(
            String, '/auto_dock/state', self._state_cb, 10)
        self._last_tf_warning_ns = 0

    def _state_cb(self, msg):
        self.detection_enabled = msg.data in {
            'SEARCH_ARUCO', 'VISUAL_APPROACH'}
        self._update_perception_subscriptions()

    def _update_perception_subscriptions(self):
        enabled = (
            self.detection_enabled
            or bool(self.get_parameter('detect_while_idle').value)
        )
        if enabled and self.image_subscription is None:
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.camera_info_subscription = self.create_subscription(
                CameraInfo, self.camera_info_topic, self._camera_info_cb,
                qos_profile_sensor_data)
            self.image_subscription = self.create_subscription(
                Image, self.image_topic, self._image_cb,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        elif not enabled and self.image_subscription is not None:
            self.destroy_subscription(self.image_subscription)
            self.destroy_subscription(self.camera_info_subscription)
            if self.tf_listener is not None:
                self.tf_listener.unregister()
            self.image_subscription = None
            self.camera_info_subscription = None
            self.tf_listener = None

    def _camera_info_cb(self, msg):
        self.camera_matrix = np.asarray(msg.k, dtype=np.float64).reshape(3, 3)
        self.distortion = np.asarray(msg.d, dtype=np.float64)
        self.camera_frame = msg.header.frame_id

    def _detect(self, gray):
        if self.detector is not None:
            return self.detector.detectMarkers(gray)[:2]
        corners, ids, _ = cv2.aruco.detectMarkers(
            gray, self.dictionary, parameters=self.detector_parameters)
        return corners, ids

    def _image_cb(self, msg):
        if (
            not (
                self.detection_enabled
                or bool(self.get_parameter('detect_while_idle').value)
            )
            or self.camera_matrix is None
            or not self.camera_frame
        ):
            return
        self.frames_received += 1
        self.last_input_time = time.monotonic()
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        self.last_image_age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if not 0.0 <= self.last_image_age <= 0.2:
            self.rejections['stale_image'] += 1
            return
        image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners, ids = self._detect(gray)
        if ids is None:
            self.rejections['marker_missing'] += 1
            return
        matches = np.flatnonzero(np.asarray(ids).reshape(-1) == self.marker_id)
        if matches.size == 0:
            self.rejections['wrong_marker_id'] += 1
            return
        image_points = np.asarray(corners[int(matches[0])], dtype=np.float64).reshape(4, 2)
        side_lengths = [
            np.linalg.norm(image_points[(index + 1) % 4] - image_points[index])
            for index in range(4)
        ]
        if min(side_lengths) < self.min_marker_side:
            self.rejections['marker_too_small'] += 1
            return

        half = self.marker_size / 2.0
        object_points = np.array([
            [-half, half, 0.0],
            [half, half, 0.0],
            [half, -half, 0.0],
            [-half, -half, 0.0],
        ], dtype=np.float64)
        ok, rvec, tvec = cv2.solvePnP(
            object_points,
            image_points,
            self.camera_matrix,
            self.distortion,
            flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok or float(np.asarray(tvec).reshape(3)[2]) <= 0.0:
            self.rejections['pose_invalid'] += 1
            return
        projected, _ = cv2.projectPoints(
            object_points, rvec, tvec, self.camera_matrix, self.distortion)
        reprojection_error = float(np.sqrt(np.mean(
            np.sum((projected.reshape(4, 2) - image_points) ** 2, axis=1))))
        if reprojection_error > self.max_reprojection_error:
            self.rejections['reprojection_error'] += 1
            return

        frame = msg.header.frame_id or self.camera_frame
        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame, frame, Time.from_msg(msg.header.stamp), self.tf_timeout)
        except TransformException as error:
            self.rejections['tf_unavailable'] += 1
            now_ns = self.get_clock().now().nanoseconds
            if now_ns - self._last_tf_warning_ns >= 2_000_000_000:
                self.get_logger().warning(
                    'Cannot transform ArUco pose from %s to %s: %s'
                    % (frame, self.base_frame, error))
                self._last_tf_warning_ns = now_ns
            return

        self.last_image_age = (self.get_clock().now().nanoseconds - stamp) / 1e9
        if not 0.0 <= self.last_image_age <= 0.2:
            self.rejections['processing_delay'] += 1
            return

        camera_rotation, _ = cv2.Rodrigues(rvec)
        camera_rotation, camera_translation = correct_optical_rotation(
            camera_rotation, tvec, self.optical_rotation_correction)
        marker_rotation, marker_translation = transform_marker_pose(
            camera_rotation, camera_translation, transform.transform)
        quaternion = matrix_quaternion(marker_rotation)
        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = self.base_frame
        pose.pose.position.x = float(marker_translation[0])
        pose.pose.position.y = float(marker_translation[1])
        pose.pose.position.z = float(marker_translation[2])
        pose.pose.orientation.x = float(quaternion[0])
        pose.pose.orientation.y = float(quaternion[1])
        pose.pose.orientation.z = float(quaternion[2])
        pose.pose.orientation.w = float(quaternion[3])
        self.pose_pub.publish(pose)
        self.frames_accepted += 1
        self.last_detection_time = time.monotonic()
        error_msg = Float32()
        error_msg.data = reprojection_error
        self.error_pub.publish(error_msg)

    def _publish_status(self):
        if not self.detection_enabled:
            return
        now = time.monotonic()
        message = String()
        message.data = json.dumps({
            'frames_received': self.frames_received,
            'frames_accepted': self.frames_accepted,
            'rejections': dict(self.rejections),
            'last_image_age_sec': self.last_image_age,
            'input_age_sec': None if self.last_input_time is None else now - self.last_input_time,
            'detection_age_sec': (None if self.last_detection_time is None
                                  else now - self.last_detection_time),
        })
        self.status_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = ArucoDetector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
