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


def test_docking_attempt_id_is_monotonic():
    node = make_node()
    node.docking_attempt_id = 4
    node.dock_direction_mismatch_count = 9

    assert node._begin_docking_attempt() == 5
    assert node._begin_docking_attempt() == 6
    assert node.dock_direction_mismatch_count == 0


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


def test_docking_stops_when_odom_moves_opposite_to_reverse_command():
    class FakeTime:
        def __init__(self, seconds):
            self.nanoseconds = int(seconds * 1e9)

        def __sub__(self, other):
            return FakeTime((self.nanoseconds - other.nanoseconds) / 1e9)

    node = make_node()
    node.state = DockingState.DOCKING
    node.state_start_time = FakeTime(0.0)
    node.get_clock = lambda: types.SimpleNamespace(now=lambda: FakeTime(1.2))
    node.dock_speed = 0.04
    node.dock_distance = 1.20
    node.dock_distance_min = 1.20
    node.dock_timeout = 45.0
    node.dock_timeout_margin = 10.0
    node.dock_start_xy = (0.0, 0.0)
    node.dock_start_yaw = 0.0
    node.robot_linear_x = 0.04
    node.dock_direction_guard_enabled = True
    node.dock_direction_guard_grace_sec = 0.8
    node.dock_direction_wrong_way_distance_m = 0.03
    node.dock_direction_min_speed_mps = 0.015
    node.dock_direction_mismatch_cycles = 3
    node.dock_direction_mismatch_count = 2
    node.robot_pose = types.SimpleNamespace(
        position=types.SimpleNamespace(x=0.04, y=0.0),
        orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
    )
    node.cmd_vel_pub = types.SimpleNamespace(publish=lambda _msg: None)
    stopped = []
    node._stop_robot = lambda: stopped.append(True)
    node._transition_to = lambda state: setattr(node, 'state', state)
    node.get_logger = lambda: types.SimpleNamespace(
        info=lambda *_args: None,
        warn=lambda *_args: None,
        error=lambda *_args: None,
    )

    node._handle_docking()

    assert node.state == DockingState.FAILED
    assert stopped == [True]


def test_alarm_callback_keeps_back_collision_when_charge_field_is_unavailable():
    node = make_node()
    node.state = DockingState.DOCKING
    node.is_connected = False
    node.charge_contact_active = None
    node.back_collision_active = None
    node._save_charge_latch = lambda: None
    node._stop_robot = lambda: None
    node._transition_to = lambda state: setattr(node, 'state', state)
    node.get_logger = lambda: types.SimpleNamespace(
        info=lambda *_args: None,
        warn=lambda *_args: None,
        error=lambda *_args: None,
    )

    node._alarm_cb(types.SimpleNamespace(
        data='{"charge_state":{"value":-1},"back_collision":{"value":0}}'))

    assert node.back_collision_active is True
    assert node.state == DockingState.DOCKING


def test_retry_planner_searches_neighboring_lanes_without_new_attempt_id():
    class FakeTime:
        def __init__(self, seconds):
            self.nanoseconds = int(seconds * 1e9)

        def __sub__(self, other):
            return FakeTime((self.nanoseconds - other.nanoseconds) / 1e9)

    node = make_node()
    node.docking_attempt_id = 7
    node.docking_workflow_start_time = FakeTime(0.0)
    node.get_clock = lambda: types.SimpleNamespace(now=lambda: FakeTime(1.0))
    node.state = DockingState.DOCKING
    node.is_connected = False
    node.charge_contact_active = False
    node.robot_pose = types.SimpleNamespace(
        position=types.SimpleNamespace(x=0.0, y=0.0),
        orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
    )
    node.dock_retry_count = 0
    node.dock_retry_lane_offset_m = 0.0
    node.dock_max_retries = 4
    node.dock_total_timeout_sec = 150.0
    node.dock_retry_lateral_step_m = 0.04
    node.dock_retry_max_lateral_offset_m = 0.08
    node.dock_edge_yaw_since = None
    node.dock_back_collision_since = None
    node._stop_robot = lambda: None
    node._transition_to = lambda state: setattr(node, 'state', state)
    node.get_logger = lambda: types.SimpleNamespace(
        info=lambda *_args: None,
        warn=lambda *_args: None,
        error=lambda *_args: None,
    )

    assert node._request_retry('miss_1') is True
    assert node.state == DockingState.RETRY_CLEAR
    assert node.docking_attempt_id == 7
    assert node.dock_retry_count == 1
    assert node.dock_retry_target_lane_m == pytest_approx(0.04)
    assert node.dock_retry_shift_delta_m == pytest_approx(0.04)

    node.state = DockingState.DOCKING
    node.dock_retry_lane_offset_m = 0.04
    assert node._request_retry('miss_2') is True
    assert node.dock_retry_count == 2
    assert node.dock_retry_target_lane_m == pytest_approx(-0.04)
    assert node.dock_retry_shift_delta_m == pytest_approx(-0.08)
