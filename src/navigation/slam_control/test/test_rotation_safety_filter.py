import sys
import threading
import time
import types


qos_module = sys.modules.get("rclpy.qos")
if qos_module is not None and not hasattr(qos_module, "qos_profile_sensor_data"):
    qos_module.qos_profile_sensor_data = object()

geometry_module = sys.modules.get("geometry_msgs.msg")
if geometry_module is not None and not hasattr(geometry_module.Twist(), "linear"):
    class _Twist:
        def __init__(self):
            self.linear = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
            self.angular = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)

    geometry_module.Twist = _Twist

if "sensor_msgs.msg" not in sys.modules:
    sensor_module = types.ModuleType("sensor_msgs.msg")

    class _LaserScan:
        def __init__(self):
            self.angle_min = 0.0
            self.angle_increment = 0.0
            self.range_min = 0.0
            self.range_max = 0.0
            self.ranges = []

    sensor_module.LaserScan = _LaserScan
    sys.modules["sensor_msgs.msg"] = sensor_module

std_module = sys.modules.get("std_msgs.msg")
if std_module is not None and not hasattr(std_module, "Bool"):
    std_module.Bool = type("Bool", (), {})

from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan

from slam_control.rotation_safety_filter import RotationSafetyFilter


class _RecordingPublisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


def test_safe_rotation_is_released_after_collision_output_goes_silent():
    node = object.__new__(RotationSafetyFilter)
    node._lock = threading.Lock()
    node._last_raw_cmd = Twist()
    node._last_collision_cmd = Twist()
    node._last_collision_time = time.monotonic() - 1.0
    node._last_scan = LaserScan()
    node._last_scan_time = time.monotonic()
    node._docking_bypass = False
    node.collision_cmd_timeout = 0.6
    node.scan_timeout = 0.35
    node.linear_epsilon = 0.012
    node.angular_epsilon = 0.03
    node.blocked_linear_epsilon = 0.01
    node.blocked_angular_ratio = 0.25
    node.min_prediction_angle = 0.18
    node.prediction_time = 0.8
    node.angle_step = 0.0872665
    node.min_valid_range = 0.05
    node.max_released_angular_speed = 0.30
    node._pub = _RecordingPublisher()
    node._log_throttled = lambda *_args: None

    raw_cmd = Twist()
    raw_cmd.angular.z = 0.18

    node._raw_cmd_cb(raw_cmd)

    assert len(node._pub.messages) == 1
    assert node._pub.messages[0].linear.x == 0.0
    assert node._pub.messages[0].angular.z == 0.18
