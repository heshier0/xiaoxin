import sys
import types

import numpy as np


if 'rclpy' not in sys.modules:
    rclpy = types.ModuleType('rclpy')
    for child in ('duration', 'node', 'qos', 'time'):
        module = types.ModuleType('rclpy.' + child)
        setattr(rclpy, child, module)
        sys.modules['rclpy.' + child] = module
    rclpy.duration.Duration = type('Duration', (), {})
    rclpy.node.Node = type('Node', (), {})
    rclpy.qos.qos_profile_sensor_data = object()
    rclpy.qos.QoSProfile = lambda **kw: types.SimpleNamespace(**kw)
    rclpy.qos.ReliabilityPolicy = types.SimpleNamespace(BEST_EFFORT=1)
    rclpy.time.Time = type('Time', (), {})
    sys.modules['rclpy'] = rclpy

cv_bridge = types.ModuleType('cv_bridge')
cv_bridge.CvBridge = type('CvBridge', (), {})
sys.modules.setdefault('cv_bridge', cv_bridge)


def install_module(name, **members):
    module = sys.modules.setdefault(name, types.ModuleType(name))
    if '.' in name:
        root_name, child_name = name.split('.', 1)
        root = sys.modules.setdefault(root_name, types.ModuleType(root_name))
        setattr(root, child_name, module)
    for member_name, value in members.items():
        if not hasattr(module, member_name):
            setattr(module, member_name, value)


install_module('geometry_msgs.msg', PoseStamped=type('PoseStamped', (), {}))
install_module(
    'sensor_msgs.msg', CameraInfo=type('CameraInfo', (), {}),
    Image=type('Image', (), {}))
install_module(
    'std_msgs.msg', Float32=type('Float32', (), {}),
    String=type('String', (), {}))
install_module(
    'tf2_ros', Buffer=type('Buffer', (), {}),
    TransformException=type('TransformException', (Exception,), {}),
    TransformListener=type('TransformListener', (), {}))

from slam_control.aruco_detector import (
    ArucoDetector,
    correct_optical_rotation,
    matrix_quaternion,
    quaternion_matrix,
    transform_marker_pose,
)


def test_perception_subscriptions_exist_only_while_detection_is_enabled(
        monkeypatch):
    detector = object.__new__(ArucoDetector)
    detector.detection_enabled = False
    detector.image_topic = '/camera/image_raw'
    detector.camera_info_topic = '/camera/camera_info'
    detector.image_subscription = None
    detector.camera_info_subscription = None
    detector.tf_buffer = object()
    detector.tf_listener = None
    detector.get_parameter = lambda _name: types.SimpleNamespace(value=False)
    camera_info_subscription = object()
    image_subscription = object()
    created = iter((camera_info_subscription, image_subscription))
    destroyed = []
    detector.create_subscription = lambda *_args: next(created)
    detector.destroy_subscription = lambda subscription: destroyed.append(subscription)
    listener = types.SimpleNamespace(unregister=lambda: destroyed.append('tf'))
    monkeypatch.setattr(
        'slam_control.aruco_detector.TransformListener',
        lambda *_args: listener)

    detector._update_perception_subscriptions()
    assert detector.image_subscription is None

    detector.detection_enabled = True
    detector._update_perception_subscriptions()
    assert detector.image_subscription is image_subscription
    assert detector.camera_info_subscription is camera_info_subscription
    assert detector.tf_listener is listener

    detector.detection_enabled = False
    detector._update_perception_subscriptions()
    assert detector.image_subscription is None
    assert detector.camera_info_subscription is None
    assert detector.tf_listener is None
    assert destroyed == [image_subscription, camera_info_subscription, 'tf']


def test_image_rotation_is_removed_before_camera_tf():
    rotation, translation = correct_optical_rotation(
        np.eye(3), [1.0, 2.0, 3.0], -180.0)

    assert np.allclose(translation, [-1.0, -2.0, 3.0], atol=1e-9)
    assert np.allclose(
        rotation,
        np.diag([-1.0, -1.0, 1.0]),
        atol=1e-9)


def test_rotation_matrix_quaternion_round_trip():
    rotation = np.array([
        [0.0, 0.0, -1.0],
        [0.0, 1.0, 0.0],
        [1.0, 0.0, 0.0],
    ])

    quaternion = matrix_quaternion(rotation)

    assert np.allclose(quaternion_matrix(*quaternion), rotation, atol=1e-9)


def test_camera_pose_is_transformed_into_base_frame():
    transform = types.SimpleNamespace(
        rotation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
        translation=types.SimpleNamespace(x=1.0, y=2.0, z=3.0),
    )

    rotation, translation = transform_marker_pose(
        np.eye(3), [0.5, -0.2, 1.0], transform)

    assert np.allclose(rotation, np.eye(3))
    assert np.allclose(translation, [1.5, 1.8, 4.0])


def test_legacy_detector_processes_image_without_new_age_gate(monkeypatch):
    from collections import Counter
    detector = object.__new__(ArucoDetector)
    detector.detection_enabled = True
    detector.camera_matrix = np.eye(3)
    detector.camera_frame = 'camera'
    detector.frames_received = 0
    detector.rejections = Counter()
    detector.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=10_000_000_000))
    detector.bridge = types.SimpleNamespace(imgmsg_to_cv2=lambda *_a, **_k: np.zeros((8, 8, 3), dtype=np.uint8))
    calls = []
    detector._detect = lambda gray: calls.append(True) or ([], None)
    msg = types.SimpleNamespace(header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=9, nanosec=0)))
    detector._image_cb(msg)
    assert calls == [True]
    assert detector.rejections['marker_missing'] == 1
    assert detector.rejections['stale_image'] == 0



def test_perception_status_exposes_input_acceptance_and_rejection_counts():
    from collections import Counter
    detector = object.__new__(ArucoDetector)
    detector.detection_enabled = True
    detector.frames_received = 10
    detector.frames_accepted = 2
    detector.rejections = Counter(marker_missing=8)
    detector.last_image_age = 0.05
    detector.last_input_time = None
    detector.last_detection_time = None
    output = []
    detector.status_pub = types.SimpleNamespace(publish=lambda msg: output.append(msg.data))
    detector._publish_status()
    import json
    data = json.loads(output[0])
    assert data['frames_accepted'] == 2
    assert data['rejections'] == {'marker_missing': 8}
    assert data['last_image_age_sec'] == 0.05
