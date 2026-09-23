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


def test_odom_approach_turns_only_after_safe_progress_stalls():
    assert odom_approach_stall_action(
        0.295, 0.295, 2.1, 0.01, 0.20, 2.0) == 'turn'
    assert odom_approach_stall_action(
        0.05, 0.05, 2.1, 0.01, 0.20, 2.0) == 'fail'
    assert odom_approach_stall_action(
        0.25, 0.23, 0.1, 0.01, 0.20, 2.0) == 'progress'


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
