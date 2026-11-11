import sys
import math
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


def test_rotation_stops_after_collision_output_goes_silent():
    node = _rotation_node()
    raw_cmd = Twist()
    raw_cmd.angular.z = 0.18
    node._last_collision_time -= 1.0
    node._raw_cmd_cb(raw_cmd)
    assert len(node._pub.messages) == 1
    assert node._pub.messages[0].linear.x == 0.0
    assert node._pub.messages[0].angular.z == 0.0


def test_watchdog_stops_moving_robot_when_collision_monitor_exits():
    node = _rotation_node()
    command = Twist()
    command.linear.x = 0.3
    node._publish_safe(command)
    assert node._pub.messages[-1].linear.x == 0.3
    node._last_collision_time -= 1.0
    node._safety_watchdog()
    assert node._pub.messages[-1].linear.x == 0.0
    # 失联后新的上游速度和旋转也不能重新启动车体。
    node._raw_cmd_cb(command)
    assert node._pub.messages[-1].linear.x == 0.0


def test_unsafe_rotation_is_stopped_even_when_collision_monitor_allows_it():
    node = _rotation_node()
    node._last_scan.ranges = [2.0] * 720
    node._last_scan.ranges[359] = 0.10
    raw_cmd = Twist()
    raw_cmd.angular.z = 0.18
    collision_cmd = Twist()
    collision_cmd.angular.z = 0.18

    node._process_collision_cmd(
        raw_cmd, collision_cmd, node._last_scan, 0.0, False)

    assert node._pub.messages[-1].linear.x == 0.0
    assert node._pub.messages[-1].angular.z == 0.0


def _escape_node():
    from test_recent_retrace import trail
    node = _rotation_node()
    now = time.monotonic()
    node._retrace_trail = trail()
    node._retrace_trail.samples = type(node._retrace_trail.samples)(
        (now - (104 - stamp), pose, frame)
        for stamp, pose, frame in node._retrace_trail.samples)
    node._escape_owner = 'idle'
    node._escape_owner_time = 0.0
    node._escape_corridor = None
    node._depth_status = None
    node._depth_status_time = 0.0
    node._escape_owner_cb(types.SimpleNamespace(data='escape'))
    node._last_raw_time = now
    return node


def test_retrace_releases_front_stop_under_independent_trail_guard():
    node = _escape_node()
    node._last_scan.angle_min = -math.radians(100)
    node._last_scan.angle_increment = math.radians(200) / 719
    cmd = Twist()
    cmd.linear.x = -0.05
    node._process_collision_cmd(cmd, Twist(), node._last_scan, 0.0, False)
    assert node._pub.messages[-1].linear.x == -0.05
    node._escape_owner = 'alignment'
    node._publish_safe(cmd)
    assert node._pub.messages[-1].linear.x == 0.0


def test_retrace_expires_and_stops_at_distance_even_with_owner_heartbeat():
    for failure in ('owner', 'raw', 'odom', 'deadline', 'distance', 'lateral', 'yaw', 'hardware', 'speed', 'depth'):
        node = _escape_node()
        cmd = Twist()
        cmd.linear.x = -0.05
        if failure == 'owner':
            node._escape_owner_time -= 1
        elif failure == 'raw':
            node._last_raw_time -= 1
        elif failure == 'odom':
            node._retrace_trail.samples[-1] = (time.monotonic() - 1, (0.4, 0, 0), ('odom', 'base_link'))
        elif failure == 'deadline':
            node._escape_started -= 13
        elif failure in {'distance', 'lateral', 'yaw'}:
            pose = {'distance': (0.14, 0, 0), 'lateral': (0.3, 0.04, 0), 'yaw': (0.3, 0, 0.1)}[failure]
            node._retrace_trail.samples[-1] = (time.monotonic(), pose, ('odom', 'base_link'))
        elif failure == 'hardware':
            node._alarm_values['back_collision'] = 0
        elif failure == 'speed':
            cmd.linear.x = -0.1
        elif failure == 'depth':
            node.use_depth_obstacles = True
        node._process_collision_cmd(cmd, Twist(), node._last_scan, 0.0, False)
        assert node._pub.messages[-1].linear.x == 0.0, failure


def test_docking_bypass_remains_independent_of_expired_retrace():
    node = _escape_node()
    node._escape_started -= 13
    node._docking_bypass = True
    node._docking_state = 'BACK_IN_CONTACT'
    node._docking_state_time = time.monotonic()
    node._last_scan = None
    cmd = Twist()
    cmd.linear.x = -0.05
    node._process_collision_cmd(cmd, Twist(), None, 10.0, True)
    assert node._pub.messages[-1].linear.x == -0.05


def test_retrace_stops_for_observed_rear_obstacle_and_watchdog_lease_expiry():
    from test_motion_safety import put_point
    node = _escape_node()
    cmd = Twist()
    cmd.linear.x = -0.05
    put_point(node._last_scan, -0.32, 0)
    node._process_collision_cmd(cmd, Twist(), node._last_scan, 0.0, False)
    assert node._pub.messages[-1].linear.x == 0
    node = _escape_node()
    node._publish_safe(cmd)
    assert node._pub.messages[-1].linear.x == -0.05
    node._escape_owner_time -= 1
    node._safety_watchdog()
    assert node._pub.messages[-1].linear.x == 0


def _rotation_node():
    node = object.__new__(RotationSafetyFilter)
    node._lock = threading.Lock()
    node._last_raw_cmd = Twist()
    node._last_collision_cmd = Twist()
    node._last_collision_time = time.monotonic()
    node._collision_active_time = float('-inf')
    node._last_scan = LaserScan()
    node._last_scan.angle_min = -3.14159265
    node._last_scan.angle_increment = 6.2831853 / 719
    node._last_scan.range_min = 0.05
    node._last_scan.range_max = 10.0
    node._last_scan.ranges = [2.0] * 720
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
    node.front = 0.42507
    node.footprint_padding = 0.055
    node.rear = -0.29723
    node.half_width = 0.352805
    node.laser_flip_y = True
    node.laser_offset_x = 0.29374
    node.laser_offset_y = -0.003
    node.laser_cos_yaw = 1.0
    node.laser_sin_yaw = 0.0
    node._pub = _RecordingPublisher()
    node._log_throttled = lambda *_args: None
    _hardware_ready(node)

    return node


def _hardware_ready(node):
    node.blocked_linear_epsilon = 0.01
    node._alarm_values = {key: 1 for key in
                          ('urgent_stop', 'front_collision', 'back_collision')}
    node._last_requested_cmd = Twist()
    node._docking_bypass = False
    node._docking_state = 'IDLE'
    node._docking_state_time = 0.0
    node._last_raw_time = 0.0
    node.collision_cmd_timeout = 0.6
    node.use_depth_obstacles = False


def _safety_node():
    node = _rotation_node()
    node._last_scan = None
    node._last_scan_time = 0.0
    return node


def test_ultrasonic_values_and_timeout_cannot_change_final_motion():
    for ranges in (None, [], [-3] * 5, [1] * 5, [50] * 5, [32767] * 5):
        node = _rotation_node()
        # 注入历史字段，证明距离值、缺失和过期均不再参与任何分支。
        node._ultrasonic = ranges
        node._ultrasonic_time = time.monotonic() - 100.0
        cmd = Twist()
        cmd.linear.x = 0.3
        node._publish_safe(cmd)
        node._safety_watchdog()
        assert node._pub.messages[-1].linear.x == 0.3


def test_bumper_latches_across_partial_and_invalid_alarm_packets():
    node = _rotation_node()
    node._alarm_cb(types.SimpleNamespace(data='{"front_collision":{"value":0}}'))
    for packet in ('{"charge_state":{"value":1}}',
                   '{"front_collision":{"value":-1}}', '[]', 'invalid'):
        node._alarm_cb(types.SimpleNamespace(data=packet))
    cmd = Twist()
    cmd.angular.z = 0.2
    node._publish_safe(cmd)
    assert node._pub.messages[-1].angular.z == 0.0
    node._alarm_cb(types.SimpleNamespace(data='{"front_collision":{"value":1}}'))
    node._publish_safe(cmd)
    assert node._pub.messages[-1].angular.z == 0.2


def test_watchdog_stops_translation_when_primary_scan_stops():
    node = _rotation_node()
    cmd = Twist()
    cmd.linear.x = 0.3
    node._publish_safe(cmd)
    assert node._pub.messages[-1].linear.x == 0.3
    node._last_scan_time -= 1.0
    node._safety_watchdog()
    assert node._pub.messages[-1].linear.x == 0.0


def test_watchdog_stops_rotation_when_scan_stops():
    node = _rotation_node()
    command = Twist()
    command.angular.z = 0.18
    node._publish_safe(command)
    assert node._pub.messages[-1].angular.z == 0.18
    node._last_scan_time = time.monotonic() - 1.0
    node._safety_watchdog()
    assert node._pub.messages[-1].angular.z == 0.0


def test_bypass_flag_without_docking_state_cannot_override_bumper_or_missing_scan():
    node = _safety_node()
    raw = Twist()
    raw.linear.x = -0.035
    node._alarm_values['back_collision'] = 0
    node._process_collision_cmd(raw, Twist(), None, 0, True)
    assert node._pub.messages[-1].linear.x == 0.0
    node._alarm_values['back_collision'] = 1
    node._publish_safe(raw)
    assert node._pub.messages[-1].linear.x == 0.0


def test_creep_cannot_bypass_missing_primary_scan():
    node = _safety_node()
    cmd = Twist()
    cmd.linear.x = 0.005
    node._publish_safe(cmd)
    assert node._pub.messages[-1].linear.x == 0.0


def test_depth_obstacle_prevents_lidar_only_yaw_override():
    node = _rotation_node()
    node.use_depth_obstacles = True
    node._depth_status_time = time.monotonic()
    node._depth_status = {'healthy': True, 'output_points': 4}
    raw = Twist()
    raw.angular.z = 0.18
    node._process_collision_cmd(raw, Twist(), node._last_scan, 0, False)
    assert node._pub.messages[-1].angular.z == 0.0


def test_empty_or_incomplete_scan_cannot_release_rotation():
    node = _rotation_node()
    for ranges in ([], [float('inf')] * 720, [2.0] * 20):
        node._last_scan.ranges = ranges
        assert not node._rotation_sweep_is_safe(node._last_scan, 0.18)


def test_docking_bypass_never_accepts_forward_creep():
    node = _rotation_node()
    raw = Twist()
    raw.linear.x = 0.005
    raw.angular.z = 0.18
    assert not node._is_docking_bypass_command(raw)


def test_primary_scan_remains_required_without_ultrasonic():
    node = _rotation_node()
    raw = Twist()
    raw.linear.x = 0.1
    node._publish_safe(raw)
    assert node._pub.messages[-1].linear.x == 0.1
    node._last_scan_time -= 1.0
    node._publish_safe(raw)
    assert node._pub.messages[-1].linear.x == 0.0


def test_reverse_requires_observed_rear_sweep_without_ultrasonic():
    node = _rotation_node()
    raw = Twist()
    raw.linear.x = -0.05
    node._publish_safe(raw)
    assert node._pub.messages[-1].linear.x == -0.05
    node._last_scan.ranges = [float('inf') if i < 180 or i > 540 else 2.0 for i in range(720)]
    node._publish_safe(raw)
    assert node._pub.messages[-1].linear.x == 0.0


def test_front_200_degree_scan_allows_forward_but_never_proves_reverse_clear():
    node = _rotation_node()
    node._last_scan.angle_min = -math.radians(100.0)
    node._last_scan.angle_increment = math.radians(200.0) / 719
    command = Twist()
    command.linear.x = 0.1
    node._publish_safe(command)
    assert node._pub.messages[-1].linear.x == 0.1
    command.linear.x = -0.05
    node._publish_safe(command)
    assert node._pub.messages[-1].linear.x == 0.0


def test_sparse_front_returns_do_not_stop_normal_forward_motion():
    node = _rotation_node()
    node._last_scan.ranges = [
        3.0 if 160 <= i <= 560 and i % 3 == 0 else float('inf')
        for i in range(720)]
    command = Twist()
    command.linear.x = 0.1
    node._publish_safe(command)
    assert node._pub.messages[-1].linear.x == 0.1
    node._safety_watchdog()
    assert node._pub.messages[-1].linear.x == 0.1

    # 稀疏回波不能掩盖前方实测障碍，也不能覆盖上游碰撞停车。
    node._last_scan.ranges[360] = 0.16
    node._scan_cb(node._last_scan)
    node._publish_safe(command)
    assert node._pub.messages[-1].linear.x == 0.0
    node._last_scan.ranges[360] = 3.0
    node._scan_cb(node._last_scan)
    node._process_collision_cmd(command, Twist(), node._last_scan, 0.0, False)
    assert node._pub.messages[-1].linear.x == 0.0


def test_sparse_scan_allows_daily_yaw_but_not_observed_obstacle():
    node = _rotation_node()
    node._last_scan.ranges = [
        3.0 if 160 <= i <= 560 and i % 3 == 0 else float('inf')
        for i in range(720)]
    command = Twist()
    command.angular.z = -0.18
    node._process_collision_cmd(command, Twist(), node._last_scan, 0.0, False)
    assert node._pub.messages[-1].angular.z == -0.18
    node._last_scan.ranges[360] = 0.1
    reported = []
    node._report_motion_safety = lambda reason, cmd: reported.append((reason, cmd.angular.z))
    node._process_collision_cmd(command, command, node._last_scan, 0.0, False)
    assert node._pub.messages[-1].angular.z == 0.0
    assert reported[-1] == ('rotation sweep occupied', -0.18)


def test_forward_curve_checks_visible_side_obstacle_outside_stopfront_rectangle():
    node = _rotation_node()
    command = Twist()
    command.linear.x = 0.3
    node._publish_safe(command)
    assert node._pub.messages[-1].linear.x == 0.3
    # 障碍位于当前停车带侧面，但会进入左转时的车身扫掠区域。
    x, y = 0.45 - node.laser_offset_x, -(0.45 - node.laser_offset_y)
    ray = round((math.atan2(y, x) - node._last_scan.angle_min) / node._last_scan.angle_increment)
    node._last_scan.ranges[ray] = math.hypot(x, y)
    node._scan_cb(node._last_scan)
    node._publish_safe(command)
    assert node._pub.messages[-1].linear.x == 0.3
    command.angular.z = 0.4
    node._publish_safe(command)
    assert node._pub.messages[-1].linear.x == 0.0


def test_docking_reverse_ignores_lidar_and_depth_obstacles():
    node = _contact_node()
    node.use_depth_obstacles = True
    node._depth_status = {'healthy': True, 'output_points': 20}
    node._depth_status_time = time.monotonic()
    node._last_scan.angle_min = -math.radians(100)
    node._last_scan.angle_increment = math.radians(200) / 719
    node._last_scan.ranges = [0.1] * 720
    command = Twist()
    command.linear.x = -0.025
    node._process_collision_cmd(command, Twist(), node._last_scan, 0.0, True)
    assert node._pub.messages[-1].linear.x == -0.025


def _contact_node():
    node = _rotation_node()
    node._docking_bypass = True
    node._docking_state = 'BACK_IN_CONTACT'
    node._docking_state_time = time.monotonic()
    node._last_raw_time = time.monotonic()
    return node


def test_confirmed_low_speed_contact_reaches_dock_inside_normal_rear_threshold():
    for phase in ('BACK_IN_CONTACT', 'CONTACT_CREEP'):
        node = _contact_node()
        node._docking_state = phase
        raw = Twist()
        raw.linear.x = -0.025
        raw.angular.z = 0.02
        node._process_collision_cmd(raw, Twist(), None, 0.0, True)
        assert node._pub.messages[-1].linear.x == -0.025
        assert node._pub.messages[-1].angular.z == 0.02


def test_navigation_and_terminal_states_do_not_receive_docking_bypass():
    for phase in ('IDLE', 'FAILED', 'CHARGING', 'LEAVE_CHARGER'):
        node = _contact_node()
        node._docking_state = phase
        node._last_scan = None
        raw = Twist();raw.linear.x = -0.025
        node._publish_safe(raw)
        assert node._pub.messages[-1].linear.x == 0.0



def test_legacy_docking_rotation_bypasses_lidar_obstacle():
    node = _contact_node();node._docking_state = 'TURN_TO_DOCK'
    node._last_scan.ranges = [0.1] * 720
    raw = Twist();raw.angular.z = 0.18
    node._process_collision_cmd(raw, Twist(), node._last_scan, 0, True)
    assert node._pub.messages[-1].angular.z == 0.18



def test_contact_exemption_cannot_override_any_hardware_stop():
    for key in ('urgent_stop', 'front_collision', 'back_collision'):
        node = _contact_node()
        node._alarm_values[key] = 0
        raw = Twist()
        raw.linear.x = -0.025
        node._process_collision_cmd(raw, Twist(), None, 0.0, True)
        assert node._pub.messages[-1].linear.x == 0.0


def test_docking_requires_live_state_and_command_without_ultrasonic():
    for attribute in ('_docking_state_time', '_last_raw_time'):
        node = _contact_node()
        setattr(node, attribute, getattr(node, attribute) - 1.0)
        raw = Twist()
        raw.linear.x = -0.025
        node._publish_safe(raw)
        assert node._pub.messages[-1].linear.x == 0.0



def test_contact_watchdog_stops_after_controller_or_command_disappears():
    for attribute in ('_docking_state_time', '_last_raw_time'):
        node = _contact_node()
        raw = Twist()
        raw.linear.x = -0.025
        node._publish_safe(raw)
        assert node._pub.messages[-1].linear.x == -0.025
        setattr(node, attribute, getattr(node, attribute) - 1.0)
        node._safety_watchdog()
        assert node._pub.messages[-1].linear.x == 0.0


def test_contact_exemption_enforces_velocity_limits():
    for vx, vy, wz in ((0.01, 0.0, 0.0), (0.0, 0.0, 0.18),
                       (-0.06, 0.0, 0.0), (-0.025, 0.02, 0.0),
                       (-0.025, 0.0, 0.2), (-0.025, 0.0, float('nan'))):
        node = _contact_node()
        raw = Twist()
        raw.linear.x = vx
        raw.linear.y = vy
        raw.angular.z = wz
        node._publish_safe(raw)
        assert node._pub.messages[-1].linear.x == 0.0


def test_leaving_contact_clears_latched_reverse_command():
    node = _contact_node()
    raw = Twist()
    raw.linear.x = -0.025
    node._publish_safe(raw)
    node._docking_state_cb(types.SimpleNamespace(data='CHARGING'))
    assert node._last_requested_cmd.linear.x == 0.0
    assert node._pub.messages[-1].linear.x == 0.0


def test_contact_checks_fresh_commands_when_collision_output_is_silent():
    for collision in (None, Twist()):
        node = _contact_node()
        node._last_collision_cmd = collision
        node._last_collision_time = time.monotonic()
        raw = Twist()
        raw.linear.x = -0.05 - 1e-12
        node._raw_cmd_cb(raw)
        assert node._pub.messages[-1].linear.x == raw.linear.x
        raw.linear.x = -0.10
        node._raw_cmd_cb(raw)
        assert node._pub.messages[-1].linear.x == 0.0


def test_legacy_docking_bypasses_depth_obstacle_but_navigation_does_not():
    node = _contact_node();node.use_depth_obstacles = True
    node._depth_status = {'healthy': True, 'output_points': 4};node._depth_status_time = time.monotonic()
    raw = Twist();raw.linear.x = -0.025
    node._process_collision_cmd(raw, Twist(), None, 0, True)
    assert node._pub.messages[-1].linear.x == -0.025



def test_legacy_docking_forward_approach_bypasses_front_obstacle():
    node = _contact_node();node._docking_state = 'VISUAL_APPROACH'
    raw = Twist();raw.linear.x = 0.1
    node._process_collision_cmd(raw, Twist(), None, 0, True)
    assert node._pub.messages[-1].linear.x == 0.1
    node._alarm_values['front_collision'] = 0
    node._process_collision_cmd(raw, Twist(), None, 0, True)
    assert node._pub.messages[-1].linear.x == 0.0


def test_legacy_bypass_covers_only_live_bounded_docking_phases():
    for phase, vx, wz in [('SEARCH_ARUCO', 0, 0.22), ('VISUAL_APPROACH', 0.1, 0.18),
                          ('ODOM_APPROACH', 0.035, 0), ('TURN_TO_DOCK', 0, 0.28),
                          ('BACK_IN_CONTACT', -0.05, 0), ('CONTACT_CREEP', -0.025, 0),
                          ('RETRY_FORWARD', 0.1, 0), ('TURN_TO_MARKER', 0, -0.28)]:
        node = _contact_node();node._docking_state = phase
        node._last_scan = None
        raw = Twist();raw.linear.x = float(vx);raw.angular.z = float(wz)
        node._raw_cmd_cb(raw)
        assert node._pub.messages[-1].linear.x == vx
        assert node._pub.messages[-1].angular.z == wz
        node._docking_bypass = False
        node._process_collision_cmd(raw, Twist(), None, 0, False)
        assert node._pub.messages[-1].linear.x == 0.0
        assert node._pub.messages[-1].angular.z == 0.0


def test_live_monitor_silent_zero_remains_obstacle_stop_not_data_failure():
    node = _rotation_node()
    node._last_collision_time -= 2.0
    node._collision_active_time = time.monotonic()
    raw = Twist()
    raw.linear.x = 0.3
    statuses = []
    node._report_motion_safety = lambda reason, cmd: statuses.append(reason)
    node._raw_cmd_cb(raw)
    assert node._pub.messages[-1].linear.x == 0.0
    assert statuses[-1] == 'collision_stop'
    raw.linear.x = 0.0
    raw.angular.z = 0.18
    node._raw_cmd_cb(raw)
    assert node._pub.messages[-1].angular.z == 0.18
    node._collision_active_time -= 1.0
    node._raw_cmd_cb(raw)
    assert node._pub.messages[-1].angular.z == 0.0


def test_liveness_query_never_extends_old_nonzero_velocity():
    node = _rotation_node()
    node._last_collision_time -= 2.0
    node._last_collision_cmd.linear.x = 0.3
    node._collision_active_time = time.monotonic()
    assert not node._collision_is_available(time.monotonic())


def test_old_lifecycle_response_cannot_refresh_monitor_liveness():
    node = _rotation_node()
    node._last_collision_time -= 2.0
    node._collision_state_requested = time.monotonic() - 2.0
    node._collision_state_future = types.SimpleNamespace(
        done=lambda: True,
        result=lambda: types.SimpleNamespace(current_state=types.SimpleNamespace(id=3)))
    node._collision_state_client = types.SimpleNamespace(service_is_ready=lambda: False)
    node._check_collision_liveness()
    assert not node._collision_is_available(time.monotonic())


def test_unanswered_lifecycle_query_expires_and_does_not_accumulate():
    node = _rotation_node()
    pending = types.SimpleNamespace(done=lambda: False)
    node._collision_state_future = pending
    node._collision_state_requested = time.monotonic() - 2.0
    removed = []
    node._collision_state_client = types.SimpleNamespace(
        remove_pending_request=lambda future: removed.append(future), service_is_ready=lambda: False)
    node._check_collision_liveness()
    assert removed == [pending]
    assert node._collision_state_future is None
