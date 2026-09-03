import math
import sys
import types


if "rclpy" not in sys.modules:
    rclpy = types.ModuleType("rclpy")
    rclpy.node = types.ModuleType("rclpy.node")
    rclpy.qos = types.ModuleType("rclpy.qos")

    class Node:
        pass

    class QoSProfile:
        def __init__(self, *args, **kwargs):
            pass

    class ReliabilityPolicy:
        BEST_EFFORT = 1
        RELIABLE = 2

    rclpy.node.Node = Node
    rclpy.qos.QoSProfile = QoSProfile
    rclpy.qos.ReliabilityPolicy = ReliabilityPolicy
    sys.modules["rclpy"] = rclpy
    sys.modules["rclpy.node"] = rclpy.node
    sys.modules["rclpy.qos"] = rclpy.qos

for module_name, class_name in (
    ("geometry_msgs.msg", "Twist"),
    ("nav_msgs.msg", "Odometry"),
    ("std_msgs.msg", "String"),
    ("std_srvs.srv", "Empty"),
):
    if module_name not in sys.modules:
        module = types.ModuleType(module_name)
        setattr(module, class_name, type(class_name, (), {}))
        sys.modules[module_name] = module

from slam_control.auto_docking_node import AutoDockingNode, DockingState


def make_node():
    node = AutoDockingNode.__new__(AutoDockingNode)
    node.dock_yaw_hold_gain = 0.35
    node.dock_yaw_hold_max = 0.05
    node.target_yaw = 0.20
    return node


def test_charge_contact_event_is_bound_to_current_docking_attempt():
    node = make_node()
    node.state = DockingState.DOCKING
    node.is_connected = False
    node.charge_contact_active = None
    node.charge_state_value = None
    node._save_charge_latch = lambda: None
    node._stop_robot = lambda: None
    node._transition_to = lambda state: setattr(node, "state", state)
    node.get_logger = lambda: types.SimpleNamespace(
        info=lambda *_args: None,
        warn=lambda *_args: None,
        error=lambda *_args: None,
    )

    node._alarm_cb(types.SimpleNamespace(
        data='{"charge_state":{"value":1}}'))
    assert node.state == DockingState.DOCKING

    node._alarm_cb(types.SimpleNamespace(
        data='{"charge_state":{"value":0}}'))
    assert node.state == DockingState.CHARGING


def test_aligned_start_resets_stale_charging_state():
    node = make_node()
    node.state = DockingState.CHARGING
    node.is_connected = True
    node.charge_contact_active = True
    node.charge_state_value = 0
    node.robot_pose = None
    node._save_charge_latch = lambda: None
    node.get_logger = lambda: types.SimpleNamespace(
        info=lambda *_args: None,
        warn=lambda *_args: None,
    )
    node._transition_to = lambda state: setattr(node, "state", state)

    response = object()
    assert node._start_aligned_srv_cb(None, response) is response
    assert node.state == DockingState.DOCKING
    assert node.is_connected is False
    assert node.charge_contact_active is False
    assert node.charge_state_value is None


def test_docking_yaw_hold_clamps_angular_correction():
    node = make_node()

    assert node._docking_yaw_hold_angular(0.10) == pytest_approx(0.035)
    assert node._docking_yaw_hold_angular(1.00) == pytest_approx(-0.05)


def test_dock_distance_uses_contact_safety_floor():
    node = make_node()
    node.dock_distance = 0.75
    node.dock_distance_min = 1.20

    assert node._effective_dock_distance() == pytest_approx(1.20)

    node.dock_distance = 1.35

    assert node._effective_dock_distance() == pytest_approx(1.35)


def test_dock_timeout_covers_effective_reverse_distance():
    node = make_node()
    node.dock_speed = 0.04
    node.dock_distance = 0.75
    node.dock_distance_min = 1.20
    node.dock_timeout = 25.0
    node.dock_timeout_margin = 10.0

    assert node._effective_dock_timeout() == pytest_approx(40.0)


def pytest_approx(value):
    import pytest

    return pytest.approx(value, abs=1e-6)
