import importlib
import math
import sys
import types


def install_message_module(module_name, **classes):
    root_name, child_name = module_name.split('.')
    try:
        child = importlib.import_module(module_name)
        root = importlib.import_module(root_name)
    except ImportError:
        root = sys.modules.setdefault(root_name, types.ModuleType(root_name))
        child = types.ModuleType(module_name)
    for name, value in classes.items():
        if not hasattr(child, name):
            setattr(child, name, value)
    setattr(root, child_name, child)
    sys.modules[module_name] = child


try:
    rclpy = importlib.import_module('rclpy')
except ImportError:
    rclpy = types.ModuleType('rclpy')
    sys.modules['rclpy'] = rclpy
node_module = sys.modules.setdefault('rclpy.node', types.ModuleType('rclpy.node'))
qos_module = sys.modules.setdefault('rclpy.qos', types.ModuleType('rclpy.qos'))
rclpy.node = node_module
rclpy.qos = qos_module
if not hasattr(node_module, 'Node'):
    node_module.Node = type('Node', (), {})
if not hasattr(qos_module, 'QoSProfile'):
    qos_module.QoSProfile = type('QoSProfile', (), {})
if not hasattr(qos_module, 'ReliabilityPolicy'):
    qos_module.ReliabilityPolicy = types.SimpleNamespace(
        BEST_EFFORT=1, RELIABLE=2)


class BatteryState:
    POWER_SUPPLY_STATUS_CHARGING = 1


class Twist:
    def __init__(self):
        self.linear = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.angular = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)


class LaserScan:
    def __init__(self):
        self.angle_min = 0.0
        self.angle_increment = 0.0
        self.range_min = 0.0
        self.range_max = 0.0
        self.ranges = []


install_message_module(
    'geometry_msgs.msg', PoseStamped=type('PoseStamped', (), {}),
    Twist=Twist)
install_message_module('nav_msgs.msg', Odometry=type('Odometry', (), {}))
install_message_module(
    'sensor_msgs.msg', BatteryState=BatteryState, LaserScan=LaserScan)
install_message_module(
    'std_msgs.msg', Bool=type('Bool', (), {}), String=type('String', (), {}))
install_message_module('std_srvs.srv', Trigger=type('Trigger', (), {}))

from slam_control.auto_docking_node import (
    DockingState,
    RelativePoseEkf,
    expanding_search_step,
    front_approach_command,
    marker_normal_yaw,
    odom_approach_distance_if_safe,
    odom_approach_stall_action,
    ready_for_blind_turn,
    reverse_limit_from_marker,
    search_center_from_marker,
    signal_stable_since,
    yaw_correction_weight,
)


def test_charge_signal_requires_stable_confirmation_window():
    assert not signal_stable_since(10.0, 10.09, 1.0)
    assert signal_stable_since(10.0, 11.0, 1.0)
    assert not signal_stable_since(None, 11.0, 1.0)


def test_odom_approach_requires_recent_pose_in_lane():
    assert odom_approach_distance_if_safe(
        marker_x=1.164,
        marker_y=0.010,
        marker_yaw=0.155,
        target_x=0.65,
        max_distance=0.70,
        y_tolerance=0.12,
        yaw_tolerance=0.18,
    ) == pytest_approx(0.514)
    assert odom_approach_distance_if_safe(
        1.164, 0.20, 0.05, 0.65, 0.70, 0.12, 0.18) is None
    assert odom_approach_distance_if_safe(
        1.50, 0.01, 0.05, 0.65, 0.70, 0.12, 0.18) is None


def test_odom_approach_detects_stall_independently_of_travel_distance():
    assert odom_approach_stall_action(
        0.295, 0.295, 2.1, 0.01, 2.0) == 'blocked'
    assert odom_approach_stall_action(
        0.05, 0.05, 2.1, 0.01, 2.0) == 'blocked'
    assert odom_approach_stall_action(
        0.25, 0.23, 0.1, 0.01, 2.0) == 'progress'


def test_ekf_predicts_marker_motion_from_wheel_odometry():
    ekf = RelativePoseEkf(0.0008, 0.0015, 0.0015, 0.0040)
    ekf.update((1.0, 0.0, math.pi))

    predicted = ekf.predict(0.10, 0.0, 0.20)

    assert predicted[0] == pytest_approx(0.98)
    assert predicted[1] == pytest_approx(0.0)
    assert abs(abs(predicted[2]) - math.pi) < 1e-6


def test_front_approach_closes_longitudinal_and_lateral_error():
    command = front_approach_command(
        marker_x=1.0,
        marker_y=0.02,
        normal_yaw=math.pi,
        target_x=0.65,
        target_y=0.0,
        target_normal_yaw=math.pi,
        k_x=0.45,
        k_y=1.2,
        k_yaw=1.5,
        min_speed=0.02,
        max_forward_speed=0.08,
        max_reverse_speed=0.04,
        max_angular_speed=0.18,
    )

    linear, angular, x_error, y_error, yaw_error = command
    assert linear == pytest_approx(0.08)
    assert angular > 0.0
    assert x_error == pytest_approx(0.35)
    assert y_error == pytest_approx(0.02)
    assert yaw_error == pytest_approx(0.0)


def test_front_approach_aligns_in_place_when_lateral_error_is_large():
    command = front_approach_command(
        marker_x=1.44,
        marker_y=0.16,
        normal_yaw=math.pi + 0.10,
        target_x=0.65,
        target_y=0.0,
        target_normal_yaw=math.pi,
        k_x=0.45,
        k_y=1.2,
        k_yaw=1.5,
        min_speed=0.02,
        max_forward_speed=0.08,
        max_reverse_speed=0.04,
        max_angular_speed=0.18,
        drive_bearing_tol_rad=0.06,
        drive_yaw_tol_rad=0.08,
        align_angular_speed=0.12,
    )

    linear, angular, x_error, y_error, yaw_error = command
    assert linear == pytest_approx(0.0)
    assert angular > 0.0
    assert abs(angular) <= 0.12 + 1e-9
    assert x_error == pytest_approx(0.79)
    assert y_error == pytest_approx(0.16)
    assert yaw_error == pytest_approx(0.10)


def test_front_approach_keeps_driving_with_moderate_offset():
    command = front_approach_command(
        marker_x=1.10,
        marker_y=0.10,
        normal_yaw=math.pi,
        target_x=0.65,
        target_y=0.0,
        target_normal_yaw=math.pi,
        k_x=0.45,
        k_y=1.2,
        k_yaw=1.5,
        min_speed=0.02,
        max_forward_speed=0.10,
        max_reverse_speed=0.04,
        max_angular_speed=0.18,
        drive_bearing_tol_rad=0.18,
        drive_yaw_tol_rad=0.20,
        align_angular_speed=0.14,
    )

    linear, angular, x_error, y_error, yaw_error = command
    assert linear > 0.0
    assert angular > 0.0
    assert x_error == pytest_approx(0.45)
    assert y_error == pytest_approx(0.10)


def test_front_approach_far_away_follows_bearing_not_noisy_yaw():
    command = front_approach_command(
        marker_x=1.454,
        marker_y=0.053,
        normal_yaw=math.pi - 0.109,
        target_x=0.65,
        target_y=0.0,
        target_normal_yaw=math.pi,
        k_x=0.45,
        k_y=1.2,
        k_yaw=1.5,
        min_speed=0.02,
        max_forward_speed=0.08,
        max_reverse_speed=0.04,
        max_angular_speed=0.18,
        drive_bearing_tol_rad=0.06,
        drive_yaw_tol_rad=0.08,
        align_angular_speed=0.12,
        yaw_mix_near_m=0.75,
        yaw_mix_far_m=1.05,
    )

    linear, angular, x_error, y_error, yaw_error = command
    assert linear == pytest_approx(0.08)
    assert angular > 0.0
    assert x_error == pytest_approx(0.804)
    assert y_error == pytest_approx(0.053)
    assert yaw_error == pytest_approx(-0.109)


def test_yaw_correction_weight_is_zero_when_far():
    assert yaw_correction_weight(1.45, 0.75, 1.05) == pytest_approx(0.0)
    assert yaw_correction_weight(0.70, 0.75, 1.05) == pytest_approx(1.0)
    assert yaw_correction_weight(0.90, 0.75, 1.05) == pytest_approx(0.5)


def test_search_center_points_toward_last_marker():
    center, direction = search_center_from_marker(0.0, (1.44, 0.16, math.pi))

    assert direction == pytest_approx(1.0)
    assert center == pytest_approx(math.atan2(0.16, 1.44))


def test_expanding_search_grows_after_reaching_amplitude():
    angular, direction, amplitude = expanding_search_step(
        current_yaw=0.30,
        center_yaw=0.0,
        amplitude=0.30,
        direction=1.0,
        angular_speed=0.12,
        max_amplitude=1.05,
        amplitude_step=0.25,
    )

    assert direction == pytest_approx(-1.0)
    assert amplitude == pytest_approx(0.55)
    assert angular == pytest_approx(-0.12)


def test_marker_normal_uses_marker_z_axis():
    half_angle = -math.pi / 4.0
    quaternion = types.SimpleNamespace(
        x=0.0, y=math.sin(half_angle), z=0.0, w=math.cos(half_angle))

    yaw = marker_normal_yaw(quaternion)

    assert abs(abs(yaw) - math.pi) < 1e-6


def test_ready_for_blind_turn_requires_range_and_lane():
    # 1.1m 处只是接近点，还不能转身；收到 0.65±0.18m 且横向 ±12cm 才转。
    assert not ready_for_blind_turn(
        0.10, 0.12, marker_x=1.10, max_marker_x=2.2, target_x=0.65, x_tol=0.18)
    assert ready_for_blind_turn(
        0.10, 0.12, marker_x=0.75, max_marker_x=2.2, target_x=0.65, x_tol=0.18)
    assert ready_for_blind_turn(
        0.025, 0.12, marker_x=0.65, max_marker_x=2.2, target_x=0.65, x_tol=0.18)
    assert not ready_for_blind_turn(
        0.20, 0.12, marker_x=0.70, max_marker_x=2.2, target_x=0.65, x_tol=0.18)
    assert not ready_for_blind_turn(
        0.02, 0.12, marker_x=2.40, max_marker_x=2.2, target_x=0.65, x_tol=0.18)


def test_reverse_limit_grows_when_turning_farther_than_calibration():
    # 校准：0.65m 处转身倒 0.30m。现场在 0.80m 处转身必须多倒约 0.25m。
    assert reverse_limit_from_marker(0.65, 0.65, 0.30, extra_m=0.10) == pytest_approx(0.40)
    assert reverse_limit_from_marker(0.796, 0.65, 0.30, extra_m=0.10) == pytest_approx(0.546)
    assert reverse_limit_from_marker(0.30, 0.65, 0.30, extra_m=0.10) == pytest_approx(0.30)
    assert reverse_limit_from_marker(2.0, 0.65, 0.30, extra_m=0.10, max_m=1.20) == pytest_approx(1.20)


def test_front_camera_flow_turns_before_blind_back_in():
    assert DockingState.ODOM_APPROACH.value == 'ODOM_APPROACH'
    assert DockingState.TURN_TO_DOCK.value == 'TURN_TO_DOCK'
    assert DockingState.BACK_IN_CONTACT.value == 'BACK_IN_CONTACT'
    assert DockingState.CONTACT_CREEP.value == 'CONTACT_CREEP'


def pytest_approx(value):
    import pytest

    return pytest.approx(value, abs=1e-6)


def marker_test_node(monkeypatch):
    from slam_control.auto_docking_node import AutoDockingNode
    now = [10.0]
    monkeypatch.setattr('slam_control.auto_docking_node.time.monotonic', lambda: now[0])
    node = object.__new__(AutoDockingNode)
    node.state = DockingState.SEARCH_ARUCO
    node.base_frame = 'base_link'
    node.filter = RelativePoseEkf(0.0008, 0.0015, 0.0015, 0.004)
    node.visual_hold_sec = 0.2
    node.last_marker_stamp = 0
    node.last_visual_time = float('-inf')
    node.visual_lock_started = None
    node.visual_lock_samples = 0
    node.odom_angular = 0.0
    node.get_clock = lambda: types.SimpleNamespace(
        now=lambda: types.SimpleNamespace(nanoseconds=int(now[0] * 1e9)))
    node._stop = lambda: None
    node._transition = lambda state: setattr(node, 'state', state)
    return node, now


def marker_message(stamp, x=1.2, y=0.0):
    nanoseconds = int(stamp * 1e9)
    return types.SimpleNamespace(
        header=types.SimpleNamespace(frame_id='base_link', stamp=types.SimpleNamespace(
            sec=nanoseconds // 1_000_000_000, nanosec=nanoseconds % 1_000_000_000)),
        pose=types.SimpleNamespace(
            position=types.SimpleNamespace(x=x, y=y),
            orientation=types.SimpleNamespace(x=0.0, y=-math.sqrt(0.5), z=0.0,
                                              w=math.sqrt(0.5))))


def test_marker_reacquisition_requires_stable_fresh_observations(monkeypatch):
    node, now = marker_test_node(monkeypatch)
    node._marker_cb(marker_message(now[0]))
    assert node.state == DockingState.SEARCH_ARUCO
    now[0] = 10.1
    node._marker_cb(marker_message(now[0]))
    assert node.state == DockingState.SEARCH_ARUCO
    now[0] = 10.22
    node._marker_cb(marker_message(now[0]))
    assert node.state == DockingState.VISUAL_APPROACH


def test_stale_duplicate_future_and_invalid_marker_do_not_refresh_lock(monkeypatch):
    node, now = marker_test_node(monkeypatch)
    for msg in (marker_message(9.0), marker_message(11.0),
                marker_message(10.0, x=float('nan'))):
        node._marker_cb(msg)
    assert node.last_visual_time == float('-inf')
    node._marker_cb(marker_message(10.0))
    now[0] = 10.1
    node._marker_cb(marker_message(10.0))
    assert node.last_visual_time == 10.0
    assert node.visual_lock_samples == 1


def test_marker_lock_restarts_after_gap_jump_or_ongoing_rotation(monkeypatch):
    for fault in ('gap', 'jump', 'rotating'):
        node, now = marker_test_node(monkeypatch)
        node._marker_cb(marker_message(now[0]))
        now[0] = 10.1
        node._marker_cb(marker_message(now[0]))
        now[0] = 10.4 if fault == 'gap' else 10.22
        if fault == 'rotating':
            node.odom_angular = 0.2
        node._marker_cb(marker_message(now[0], y=0.4 if fault == 'jump' else 0.0))
        assert node.state == DockingState.SEARCH_ARUCO
        assert node.visual_lock_samples == 1


def test_search_stops_while_confirming_marker_but_resumes_after_loss(monkeypatch):
    node, now = marker_test_node(monkeypatch)
    node.state_started = 9.0
    node.search_timeout_sec = 20.0
    node.search_look_ahead_sec = 0.3
    node.search_switch_time = 9.0
    node.search_switch_sec = 1.6
    node.search_direction = 1.0
    node.search_angular_speed = 0.22
    node.search_center_yaw = None
    node._current_yaw = lambda: None
    stopped, commands = [], []
    node._stop = lambda: stopped.append(True)
    node._publish_cmd = lambda **kw: commands.append(kw)
    node._marker_cb(marker_message(now[0]))
    node._handle_search()
    assert stopped and not commands
    now[0] = 10.4
    node._handle_search()
    assert len(commands) == 1


def docking_pose_node():
    from slam_control.auto_docking_node import AutoDockingNode
    node = object.__new__(AutoDockingNode)
    node.filter = RelativePoseEkf(0.0008, 0.0015, 0.0015, 0.004)
    node.target_marker_x_m = 0.65
    node.target_marker_y_m = 0.0
    node.target_normal_yaw_rad = math.pi
    node.turn_x_tol_m = 0.18
    node.turn_y_tol_m = 0.12
    node.turn_max_marker_x_m = 2.2
    node.odom_approach_y_tol_m = 0.12
    node.odom_approach_yaw_tol_rad = 0.18
    node.blind_reverse_distance_m = 0.30
    node.reverse_contact_extra_m = 0.18
    node.max_reverse_distance_m = 1.20
    return node


def test_turn_geometry_rejects_unaligned_too_close_or_unreachable_dock():
    node = docking_pose_node()
    for pose in (None, (1.1, 0.2, math.pi), (1.1, 0.0, math.pi + 0.3),
                 (0.40, 0.0, math.pi), (1.6, 0.0, math.pi),
                 (float('nan'), 0.0, math.pi)):
        node.filter.state = pose
        assert not node._dock_turn_pose_is_safe()
    node.filter.state = (1.08, 0.025, math.pi + 0.07)
    assert node._dock_turn_pose_is_safe()


def test_early_stop_uses_dock_pose_instead_of_twenty_cm_gate(monkeypatch):
    import time
    for offset, expected in ((0.025, 'turn'), (0.2, DockingState.FAILED)):
        node = docking_pose_node()
        node.filter.state = (1.08, offset, math.pi)
        node.state_started = time.monotonic() - 5
        node.odom_approach_target_yaw = 0.0
        node.odom_approach_distance = 0.6
        node.odom_approach_last_progress = 0.172
        node.odom_approach_last_progress_time = time.monotonic() - 2.1
        node.odom_approach_progress_epsilon_m = 0.01
        node.odom_approach_stall_sec = 2.0
        node._distance_from_motion_start = lambda: 0.172
        node._stop = lambda: None
        events = []
        node._begin_turn = lambda _state: events.append('turn')
        node._transition = lambda state: events.append(state)
        node.get_logger = lambda: types.SimpleNamespace(info=lambda *_: None, error=lambda *_: None)
        node._handle_odom_approach()
        assert events == [expected]


def test_charge_contact_stops_before_debounce_confirmation(monkeypatch):
    node = docking_pose_node()
    now = [10.0]
    monkeypatch.setattr('slam_control.auto_docking_node.time.monotonic', lambda: now[0])
    node.state = DockingState.BACK_IN_CONTACT
    node.last_predict_time = 9.95
    node._charging_active = lambda: True
    node.charge_active_since = 9.9
    node.charge_confirm_sec = 1.0
    node._last_state_publish_time = 10.0
    stops, states = [], []
    node._stop = lambda: stops.append(True)
    node._transition = lambda state: states.append(state)
    node._control_loop()
    assert stops == [True] and not states
    now[0] = 11.0
    node._control_loop()
    assert states == [DockingState.CHARGING]


def test_missing_odometry_prevents_final_contact_motion(monkeypatch):
    node = docking_pose_node()
    monkeypatch.setattr('slam_control.auto_docking_node.time.monotonic', lambda: 10.0)
    node.state = DockingState.BACK_IN_CONTACT
    node.state_started = 5.0
    node.last_predict_time = 9.95
    node.last_odom_time = 8.0
    node._charging_active = lambda: False
    stops, states = [], []
    node._stop = lambda: stops.append(True)
    node._transition = lambda state: states.append(state)
    node.get_logger = lambda: types.SimpleNamespace(error=lambda *_: None)
    node._control_loop()
    assert stops and states == [DockingState.FAILED]
