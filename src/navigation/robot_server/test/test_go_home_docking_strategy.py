import ast
from contextlib import nullcontext
import math
import sys
import threading
import types
import xml.etree.ElementTree as ET
import pytest
from enum import Enum
from pathlib import Path

if "geometry_msgs.msg" not in sys.modules:
    geometry_msgs = types.ModuleType("geometry_msgs")
    geometry_msgs.msg = types.ModuleType("geometry_msgs.msg")
    sys.modules["geometry_msgs"] = geometry_msgs
    sys.modules["geometry_msgs.msg"] = geometry_msgs.msg
else:
    geometry_msgs = sys.modules["geometry_msgs"]

if not hasattr(geometry_msgs.msg, "PoseStamped"):
    class PoseStamped:
        pass

    geometry_msgs.msg.PoseStamped = PoseStamped


class Twist:
    def __init__(self):
        self.linear = types.SimpleNamespace(x=0.0)
        self.angular = types.SimpleNamespace(z=0.0)


geometry_msgs.msg.Twist = Twist

from robot_server.navigation_task_manager import (
    NavigationTaskManager,
    is_near_docked_pose,
)

# Other collected tests install a minimal Twist stub first. Keep this module's
# production reference deterministic regardless of pytest collection order.
sys.modules[NavigationTaskManager.__module__].Twist = Twist


HTTP_SERVER_PATH = (
    Path(__file__).resolve().parents[1] / "robot_server" / "http_server.py")


def load_http_server_method(name, **namespace):
    namespace.setdefault('math', math)
    import time
    namespace.setdefault('time', time)
    tree = ast.parse(HTTP_SERVER_PATH.read_text(encoding="utf-8"))
    server_class = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == "NavigationServer")
    method = next(
        node for node in server_class.body
        if isinstance(node, ast.FunctionDef) and node.name == name)
    exec(compile(ast.Module(body=[method], type_ignores=[]),
                 str(HTTP_SERVER_PATH), "exec"), namespace)
    return namespace[name]


class RobotState(Enum):
    IDLE = "IDLE"
    NAVIGATING = "NAVIGATING"
    DOCKING = "DOCKING"
    CHARGING = "CHARGING"
    LEAVING_CHARGER = "LEAVE_CHARGER"
    CANCELLING = "CANCELLING"


class TaskResult(Enum):
    SUCCEEDED = "SUCCEEDED"
    FAILED = "FAILED"
    CANCELED = "CANCELED"


class FakeNavigator:
    def operation_budget(self, deadline, canceled=None):
        return nullcontext()

    def __init__(self, pose):
        self.pose = pose
        self.goals = []
        self.cancel_count = 0
        self.result = TaskResult.SUCCEEDED

    def getCurrentPose(self):
        return self.pose

    def cancelTask(self):
        self.cancel_count += 1

    def goToPoseByPoint(self, *args, **kwargs):
        self.goals.append((args, kwargs))
        return True

    def isTaskComplete(self):
        return True

    def getResult(self):
        return self.result

    def clearLocalCostmap(self):
        return None


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


def test_dock_clearance_pose_requires_home_proximity_and_back_in_heading():
    home = {"x": 1.0, "y": 2.0, "theta": 0.0}

    assert is_near_docked_pose((1.1, 2.0, math.pi - 0.8), home, 0.45, 1.1)
    assert not is_near_docked_pose((1.6, 2.0, math.pi), home, 0.45, 1.1)
    assert not is_near_docked_pose((1.1, 2.0, 0.0), home, 0.45, 1.1)


class FakeServer:
    def __init__(self, pose):
        self.navigator = FakeNavigator(pose)
        self.home_dock_approach_distance = 1.10
        self.home_dock_approach_enabled = True
        self.home_dock_approach_retries = 0
        self.home_dock_approach_timeout = 1.0
        self.home_dock_staging_accept_distance = 0.45
        self.home_dock_final_timeout = 1.0
        self.home_dock_yaw_tolerance = 0.10
        self.home_dock_direct_align_timeout = 1.0
        self.home_dock_direct_align_min_speed = 0.04
        self.home_dock_direct_align_max_speed = 0.22
        self.home_dock_direct_control_radius = 1.20
        self.home_dock_direct_step = 0.025
        self.queue_departure_min_distance = 0.15
        self.queue_start_skip_distance = 0.05
        self.queue_home_proximity_distance = 0.45
        self.queue_home_yaw_tolerance = 0.75
        self.queue_departure_enabled = False
        self.queue_stuck_backup_enabled = True
        self.queue_stuck_backup_distance = 0.20
        self.queue_stuck_backup_speed = 0.035
        self.queue_stuck_backup_timeout = 10.0
        self.queue_stuck_direct_backup_enabled = True
        self.queue_stuck_backup_rear_x = -0.24223
        self.queue_stuck_backup_footprint_padding = 0.055
        self.queue_stuck_backup_safety_margin = 0.03
        self.queue_stuck_backup_sensor_max_age = 0.35
        self.queue_stuck_scan_max_age = 0.6
        self.queue_stuck_backup_precheck_samples = 3
        self.queue_diag_half_width = 0.297805
        self.queue_stuck_laser_offset_x = 0.29374
        self.queue_stuck_laser_offset_y = -0.003
        self.queue_stuck_laser_cos_yaw = 1.0
        self.queue_stuck_laser_sin_yaw = 0.0
        self.queue_stuck_laser_flip_y = True
        self.queue_obstacle_state_machine_enabled = True
        self.queue_obstacle_replan_distance = 1.80
        self.queue_obstacle_emergency_distance = 0.65
        self.queue_obstacle_front_half_width = 0.22
        self.queue_obstacle_far_persist_sec = 0.8
        self.queue_obstacle_replan_cooldown_sec = 5.0
        self.queue_obstacle_dynamic_wait_sec = 2.5
        self.queue_obstacle_clear_samples = 3
        self.queue_obstacle_probe_yaw = math.pi / 2.0
        self.queue_obstacle_probe_settle_sec = 0.8
        self.queue_obstacle_blocked_replan_period_sec = 1.5
        self._scan_lock = threading.Lock()
        self._last_scan = None
        self._last_scan_monotonic = 0.0
        self._scan_generation = 0
        self._nav2_data_monitor = types.SimpleNamespace(snapshot=lambda: {'ready': True})
        self._depth_status_lock = threading.Lock()
        self._depth_status = None
        self._depth_status_time = 0.0
        self._nav_task_active = threading.Event()
        self._nav_task_active.set()
        self.queue_home_landing_tolerance = 0.25
        self.queue_home_landing_skip_yaw = True
        self.queue_home_landing_skip_anchor = True
        self.queue_home_landing_skip_final_refine = True
        self.queue_segment_finalize_enabled = True
        self.queue_segment_arrival_tolerance = 0.08
        self.queue_segment_final_yaw_tolerance = 0.08
        self.queue_segment_final_timeout = 1.0
        self.queue_segment_final_stable_hold = 0.0
        self.queue_segment_xy_fail_tolerance = 0.80
        self.queue_final_align_min_speed = 0.04
        self.queue_final_align_max_speed = 0.20
        self.queue_final_direct_yaw_gain = 0.42
        self.queue_final_align_expected_speed = 0.12
        self.queue_final_align_timeout_margin = 5.0
        self.queue_final_align_max_timeout = 24.0
        self.queue_segment_anchor_enabled = True
        self.post_goal_refine_enabled = True
        self.single_approach_bearing_enabled = False
        self.go_home_behavior_tree = "go_home.xml"
        self.precise_behavior_tree = 'nav_precision.xml'
        self.cmd_vel_pub = FakePublisher()
        self.raw_cmd_vel_pub = FakePublisher()
        self.docking_bypass = False
        self._docking_collision_bypass_active = False
        self.refine_called = False
        self.navigation_phase = None
        self.state = RobotState.NAVIGATING
        self.finished = []
        self.single_self_localization_calls = []
        self.single_self_localization_tag = None
        self.queue_self_localization_calls = []
        self.manual_relocalization_updates = []
        self.single_final_refine_distance = 0.05
        self.single_final_accept_distance = 0.14
        self.single_final_yaw_align_distance = 0.14
        self.single_final_yaw_tolerance = 0.08
        self.single_final_refine_timeout = 1.0
        self.single_final_nav_wait_timeout = 0.5
        self.single_final_align_min_speed = 0.04
        self.single_final_align_max_speed = 0.20
        self.single_final_direct_yaw_gain = 0.42
        self.charge_signal_active = False

    def _check_navigation_pose_health(self, require_good=False):
        return True, ''

    def _nav2_pipeline_health(self, after=None):
        return True, ''

    def _nav2_failure_kind(self):
        return 'obstacle'

    def _normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def _distance_xy(self, x1, y1, x2, y2):
        return math.hypot(x1 - x2, y1 - y2)

    def _map_bounds_contains(self, x, y):
        return True

    def _get_state(self):
        return self.state

    def _get_internal_state_value(self):
        return self.state.value

    def _set_state(self, state):
        self.state = state

    def _ensure_undocked(self):
        return True

    def _move_clear_of_dock(self):
        return True

    def _start_bag_record(self, task_label=None):
        return True

    def _stop_bag_record(self):
        return True

    def _record_navigation_finished(self, result, mode=None):
        self.finished.append((result, mode))

    def _set_manual_relocalization_required(self, required, reason):
        self.manual_relocalization_updates.append((required, reason))

    def _sync_idle_or_charging_state(self):
        self.state = (
            RobotState.CHARGING
            if self.charge_signal_active else RobotState.IDLE)

    def _is_charge_signal_active(self, max_age=None):
        return self.charge_signal_active

    def _set_docking_collision_bypass(self, enabled, reason=""):
        self.docking_bypass = bool(enabled)
        self._docking_collision_bypass_active = bool(enabled)

    def _is_home_tag(self, tag):
        if tag is None:
            return False
        return str(tag).strip().lower().replace("-", "_") in {"tag0", "tag_0"}

    def _set_navigation_phase(self, phase):
        self.navigation_phase = phase

    def _post_goal_self_localize_after_single_goal(
            self, target_x, target_y, target_theta, tag=None):
        self.single_self_localization_calls.append((target_x, target_y, target_theta))
        self.single_self_localization_tag = tag
        return True

    def _post_goal_self_localize_after_queue_segment(
            self, idx, total, target_x, target_y, target_theta, tag=None):
        self.queue_self_localization_calls.append({
            "idx": idx,
            "total": total,
            "x": target_x,
            "y": target_y,
            "theta": target_theta,
            "tag": tag,
        })
        return True


def make_manager(pose):
    return NavigationTaskManager(FakeServer(pose), RobotState, TaskResult)


def test_aruco_handoff_preserves_post_charge_anchor(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    home_pose = {"x": 0.25, "y": 0.08, "theta": math.pi}
    states = iter(("SEARCH_ARUCO", "BACK_IN_CONTACT", "CHARGING"))
    anchors = []
    manager.server.docking_client = types.SimpleNamespace(
        start_docking=lambda: True, get_status=lambda: next(states))
    manager.server._is_charge_signal_active = lambda: True
    manager.server._on_docking_charge_confirmed = (
        lambda pose: anchors.append(pose) or False)
    monkeypatch.setattr(manager, "_prepare_home_docking_pose",
                        lambda pose, **_kw: TaskResult.SUCCEEDED)
    monkeypatch.setattr("robot_server.navigation_task_manager.time.sleep", lambda _: None)
    assert manager._complete_go_home_docking(home_pose) == TaskResult.SUCCEEDED
    assert anchors == [home_pose]
    assert manager.server.state == RobotState.CHARGING


def test_aruco_handoff_cancel_stops_controller(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    canceled = []
    def start():
        manager._cancel_requested.set()
        return True
    manager.server.docking_client = types.SimpleNamespace(
        start_docking=start, cancel_docking=lambda: canceled.append(True))
    monkeypatch.setattr(manager, "_prepare_home_docking_pose",
                        lambda pose, **_kw: TaskResult.SUCCEEDED)
    assert manager._complete_go_home_docking({}) == TaskResult.CANCELED
    assert canceled == [True]
    assert manager.server.docking_bypass is False


def make_full_scan(obstacle=None):
    count = 721
    angle_min = -math.pi
    angle_increment = 2.0 * math.pi / (count - 1)
    ranges = [5.0] * count
    if obstacle is not None:
        x, y = obstacle
        raw_x = float(x) - 0.29374
        raw_y = -(float(y) - (-0.003))
        angle = math.atan2(raw_y, raw_x)
        index = round((angle - angle_min) / angle_increment)
        ranges[max(0, min(count - 1, index))] = math.hypot(raw_x, raw_y)
    return types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=types.SimpleNamespace(
            sec=int(sys.modules[NavigationTaskManager.__module__].time.time()), nanosec=0)),
        ranges=ranges,
        angle_min=angle_min,
        angle_increment=angle_increment,
        range_min=0.05,
        range_max=10.0,
    )


def test_home_pre_dock_is_behind_tag0_open_side():
    manager = make_manager((0.0, 0.0, 0.0))

    x, y, yaw = manager._home_dock_approach_pose(
        {"x": 0.25, "y": 0.08, "theta": math.pi})

    assert x == pytest_approx(1.35)
    assert y == pytest_approx(0.08)
    assert yaw == pytest_approx(math.pi)


def test_prepare_home_docking_pose_uses_nav2_then_faces_front_camera_to_marker(monkeypatch):
    manager = make_manager((0.25, 0.08, math.pi))
    monkeypatch.setattr(manager, '_wait_navigation_with_recovery', lambda *a, **k: manager.navigator.result)
    called = {"heading": 0}

    def align_heading(*_args, **_kwargs):
        called["heading"] += 1
        return True

    monkeypatch.setattr(manager, "_direct_align_yaw", align_heading)

    result = manager._prepare_home_docking_pose({"x": 0.25, "y": 0.08, "theta": math.pi})

    assert result == TaskResult.SUCCEEDED
    assert manager.navigator.cancel_count == 1
    assert len(manager.navigator.goals) == 1
    args, kwargs = manager.navigator.goals[0]
    assert kwargs["behavior_tree"] == "go_home.xml"
    assert args[0] == pytest_approx(1.35)
    assert args[1] == pytest_approx(0.08)
    assert called["heading"] == 1


def test_go_home_virtual_approach_uses_travel_bearing_not_dock_yaw(monkeypatch):
    manager = make_manager((-1.60, -1.61, 0.0))
    monkeypatch.setattr(manager, '_wait_navigation_with_recovery', lambda *a, **k: manager.navigator.result)
    tag0 = {"x": 0.25, "y": 0.08, "theta": math.pi}
    called = {"heading": []}

    def align_heading(target_theta, *_args, **_kwargs):
        called["heading"].append(target_theta)
        return True

    monkeypatch.setattr(manager, "_direct_align_yaw", align_heading)

    result = manager._prepare_home_docking_pose(tag0)

    assert result == TaskResult.SUCCEEDED
    assert len(manager.navigator.goals) == 1
    args, kwargs = manager.navigator.goals[0]
    assert kwargs["behavior_tree"] == "go_home.xml"
    assert args[0] == pytest_approx(1.35)
    assert args[1] == pytest_approx(0.08)
    expected_yaw = math.atan2(0.08 - (-1.61), 1.35 - (-1.60))
    assert args[2] == pytest_approx(expected_yaw)
    assert abs(args[2] - math.pi) > 1.0
    assert called["heading"] == [pytest_approx(math.pi)]


def test_go_home_pre_heading_timeout_continues_to_nav2_handoff(monkeypatch):
    manager = make_manager((0.10, -0.52, 2.16))
    monkeypatch.setattr(manager, '_wait_navigation_with_recovery', lambda *a, **k: manager.navigator.result)
    tag0 = {"x": 0.25, "y": 0.08, "theta": math.pi}
    called = {"heading": 0}

    def align_heading(*_args, **_kwargs):
        called["heading"] += 1
        return False

    monkeypatch.setattr(manager, "_direct_align_yaw", align_heading)

    result = manager._prepare_home_docking_pose(tag0)

    assert result == TaskResult.SUCCEEDED
    assert called["heading"] == 1
    assert len(manager.navigator.goals) == 1


def test_go_home_pre_heading_timeout_scales_with_initial_yaw_error(monkeypatch):
    manager = make_manager((0.10, -0.52, 2.16))
    monkeypatch.setattr(manager, '_wait_navigation_with_recovery', lambda *a, **k: manager.navigator.result)
    manager.server.home_dock_direct_align_timeout = 1.0
    tag0 = {"x": 0.25, "y": 0.08, "theta": math.pi}
    calls = []

    def align_heading(target, tolerance, timeout, min_speed, max_speed, label, gain=0.8):
        calls.append({
            "target": target,
            "timeout": timeout,
            "max_speed": max_speed,
            "label": label,
        })
        return True

    monkeypatch.setattr(manager, "_direct_align_yaw", align_heading)

    result = manager._prepare_home_docking_pose(tag0)

    assert result == TaskResult.SUCCEEDED
    assert len(calls) == 1
    assert calls[0]["label"] == "Go-home front camera yaw"
    assert calls[0]["timeout"] > 12.0
    assert calls[0]["target"] == pytest_approx(math.pi)
    assert calls[0]["max_speed"] == pytest_approx(0.24)


def test_go_home_nav_timeout_scales_with_distance_to_staging():
    manager = make_manager((-1.60, -1.61, 0.0))
    manager.server.home_dock_approach_timeout = 90.0
    approach_x, approach_y, _ = manager._home_dock_approach_pose(
        {"x": 0.25, "y": 0.08, "theta": math.pi})

    timeout = manager._go_home_approach_nav_timeout(approach_x, approach_y)

    assert timeout == pytest_approx(90.0)
    far = make_manager((-20.0, -20.0, 0.0))
    far.server.home_dock_approach_timeout = 90.0
    far_timeout = far._go_home_approach_nav_timeout(approach_x, approach_y)
    assert far_timeout > 90.0
    assert far_timeout <= 180.0


def test_go_home_continues_when_nav2_times_out_but_already_at_staging(monkeypatch):
    monkeypatch.setattr(NavigationTaskManager, '_wait_navigation_with_recovery', lambda self, *a, **k: self.navigator.result)
    manager = make_manager((1.35, 0.08, 0.40))
    manager.navigator.result = TaskResult.FAILED
    monkeypatch.setattr(manager, "_direct_align_yaw", lambda *_args, **_kwargs: False)

    result = manager._prepare_home_docking_pose({"x": 0.25, "y": 0.08, "theta": math.pi})

    assert result == TaskResult.SUCCEEDED
    assert len(manager.navigator.goals) == 1


def test_go_home_fails_when_nav2_misses_staging_and_robot_is_far(monkeypatch):
    monkeypatch.setattr(NavigationTaskManager, '_wait_navigation_with_recovery', lambda self, *a, **k: self.navigator.result)
    manager = make_manager((-20.0, -20.0, 0.0))
    manager.navigator.result = TaskResult.FAILED
    monkeypatch.setattr(manager, "_direct_align_yaw", lambda *_args, **_kwargs: True)

    result = manager._prepare_home_docking_pose({"x": 0.25, "y": 0.08, "theta": math.pi})

    assert result == TaskResult.FAILED
    assert len(manager.navigator.goals) == 1


def test_go_home_behavior_tree_uses_position_goal_checker_for_staging():
    navigation_src = Path(__file__).resolve().parents[2]
    tree_path = navigation_src / "slam_control" / "behavior_trees" / "go_home.xml"
    root = ET.parse(tree_path).getroot()
    follow_path = root.find(".//FollowPath")

    assert follow_path is not None
    assert follow_path.attrib["goal_checker_id"] == "position_goal_checker"


def test_docking_direct_cmd_uses_raw_cmd_vel_when_bypass_is_active():
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server._set_docking_collision_bypass(True, "test")

    manager._publish_direct_cmd(0.0, 0.12)

    assert len(manager.server.cmd_vel_pub.messages) == 0
    assert len(manager.server.raw_cmd_vel_pub.messages) == 1
    assert manager.server.raw_cmd_vel_pub.messages[-1].angular.z == pytest_approx(0.12)


def test_dock_departure_completes_at_twenty_cm_without_timeout(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    poses = iter(((0.0, 0.0, 0.0), (0.10, 0.0, 0.0), (0.20, 0.0, 0.0)))
    max_ages = []

    def read_odom(max_age=None):
        max_ages.append(max_age)
        return next(poses)

    manager._get_latest_odom_pose = read_odom

    def fail_if_time_is_read():
        raise AssertionError("dock departure must not use a time deadline")

    task_module = sys.modules[NavigationTaskManager.__module__]
    monkeypatch.setattr(task_module, "time", types.SimpleNamespace(
        time=fail_if_time_is_read,
        monotonic=lambda: 100.0,
        sleep=lambda _duration: None))

    assert manager._direct_forward(
        0.45, 0.10, "Dock safety clearance",
        completion_distance=0.20, timeout_enabled=False, use_odom=True)
    assert [message.linear.x for message in manager.server.cmd_vel_pub.messages] == [
        0.10, 0.0, 0.0, 0.0]
    assert max_ages == [0.5, 0.5, 0.5]


@pytest.mark.parametrize('feedback', [
    'persistent', 'collision_stop', 'transient', 'stale', 'previous_motion'])
def test_dock_departure_handles_live_safety_stop_without_total_timeout(monkeypatch, feedback):
    manager = make_manager((0.0, 0.0, 0.0))
    clock = [100.0]
    stopped = []

    def read_odom(max_age=None):
        # 无持续拦停时，即使超过普通直行预算，仍按实际距离完成离桩。
        return (0.20 if clock[0] >= 120.0 else 0.0, 0.0, 0.0)

    def sleep(duration):
        clock[0] += duration
        manager.server._motion_safety_status = {
            'blocked': feedback != 'transient' or clock[0] < 101.0,
            'received': 90.0 if feedback == 'stale' else clock[0],
            'requested_vx': (0.0 if feedback == 'collision_stop' else
                             -0.025 if feedback == 'previous_motion' else 0.10),
            'reason': ('collision_stop' if feedback == 'collision_stop' else
                       'forward sweep occupied or unobserved'),
        }

    manager._get_latest_odom_pose = read_odom
    manager._publish_direct_cmd = lambda *_args: None
    manager._stop_direct_cmd = lambda: stopped.append(True)
    monkeypatch.setattr(sys.modules[NavigationTaskManager.__module__], 'time',
                        types.SimpleNamespace(monotonic=lambda: clock[0], sleep=sleep))
    departed = manager._direct_forward(
        0.45, 0.10, 'Dock safety clearance',
        completion_distance=0.20, timeout_enabled=False, use_odom=True)
    assert departed is (feedback not in ('persistent', 'collision_stop'))
    assert stopped == [True]
    if feedback in ('persistent', 'collision_stop'):
        assert clock[0] < 103.0
        assert manager._navigation_failure[0] == 'LEAVE_CHARGER_FAILED'
        assert manager.server._motion_safety_status['reason'] in manager._navigation_failure[1]
    else:
        assert clock[0] >= 120.0
        assert manager._navigation_failure is None


def test_dock_departure_cancel_is_persistent_and_stops_robot():
    manager = make_manager((0.0, 0.0, 0.0))
    manager.active.set()

    manager.cancel()

    assert manager._cancel_requested.is_set()
    assert manager.server.state == RobotState.CANCELLING
    assert manager.server.navigator.cancel_count == 1
    assert [message.linear.x for message in manager.server.cmd_vel_pub.messages] == [
        0.0, 0.0, 0.0]


def test_cancel_while_idle_returns_to_idle_without_latching_cancel():
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.state = RobotState.IDLE

    manager.cancel()

    assert not manager._cancel_requested.is_set()
    assert manager.server.state == RobotState.IDLE
    assert manager.server.navigator.cancel_count == 1


def test_cancel_during_departure_is_recorded_as_canceled():
    manager = make_manager((0.0, 0.0, 0.0))

    def canceled_departure():
        manager._cancel_requested.set()
        return False

    manager.server._ensure_undocked = canceled_departure

    manager.run_navigation_task(
        "SINGLE", {"x": 1.0, "y": 0.0, "theta": 0.0})

    assert manager.server.finished[-1] == (TaskResult.CANCELED, "SINGLE")
    assert manager.server.navigator.goals == []
    assert not manager._cancel_requested.is_set()


def test_cancel_during_successful_departure_prevents_single_and_queue_goals():
    requests = (
        ("SINGLE", {"x": 1.0, "y": 0.0, "theta": 0.0}),
        ("WAYPOINTS", {
            "waypoints": [{"x": 1.0, "y": 0.0, "theta": 0.0}],
            "home_pose": None,
        }),
    )
    for mode, data in requests:
        manager = make_manager((0.0, 0.0, 0.0))

        def canceled_but_clear():
            manager._cancel_requested.set()
            manager.server.state = RobotState.CANCELLING
            return True

        manager.server._ensure_undocked = canceled_but_clear

        manager.run_navigation_task(mode, data)

        assert manager.server.navigator.goals == []
        assert manager.server.finished[-1] == (TaskResult.CANCELED, mode)


def test_cancel_during_successful_departure_prevents_go_home_dispatch():
    manager = make_manager((0.0, 0.0, 0.0))
    docking_calls = []

    def canceled_but_clear():
        manager._cancel_requested.set()
        manager.server.state = RobotState.CANCELLING
        return True

    manager.server._ensure_undocked = canceled_but_clear
    manager._complete_go_home_docking = lambda pose: docking_calls.append(pose)

    manager.run_go_home_task({"x": 0.0, "y": 0.0, "theta": 0.0})

    assert docking_calls == []
    assert manager.server.navigator.goals == []


def test_preexisting_cancel_prevents_nav2_goal_even_without_departure():
    manager = make_manager((0.0, 0.0, 0.0))
    manager._cancel_requested.set()
    manager.server.state = RobotState.CANCELLING
    manager.server._ensure_undocked = lambda: True

    manager.run_navigation_task(
        "SINGLE", {"x": 1.0, "y": 0.0, "theta": 0.0})

    assert manager.server.navigator.goals == []
    assert manager.server.finished[-1] == (TaskResult.CANCELED, "SINGLE")


def test_cancel_stops_nav2_before_slow_direct_stop():
    manager = make_manager((0.0, 0.0, 0.0))
    manager.active.set()
    calls = []
    manager.server.navigator.cancelTask = lambda: calls.append("nav2")
    manager.server._stop_bag_record = lambda: calls.append("bag")
    manager._stop_direct_cmd = lambda: calls.append("direct")

    manager.cancel()

    assert calls == ["nav2", "bag", "direct"]


def test_cancel_returns_while_nav2_goal_dispatch_is_blocked():
    manager = make_manager((0.0, 0.0, 0.0))
    manager.active.set()
    dispatch_started = threading.Event()
    dispatch_release = threading.Event()
    dispatch_result = []

    def blocked_action():
        dispatch_started.set()
        assert dispatch_release.wait(timeout=2.0)
        manager.server.navigator.goals.append("late_goal")
        return True

    dispatch_thread = threading.Thread(
        target=lambda: dispatch_result.append(
            manager._dispatch_nav2_action(blocked_action)))
    dispatch_thread.start()
    assert dispatch_started.wait(timeout=1.0)

    cancel_thread = threading.Thread(target=manager.cancel)
    cancel_thread.start()
    cancel_thread.join(timeout=1.0)

    assert not cancel_thread.is_alive()
    assert manager._cancel_requested.is_set()

    dispatch_release.set()
    dispatch_thread.join(timeout=2.0)

    assert not dispatch_thread.is_alive()
    assert dispatch_result == [None]
    assert manager.server.navigator.cancel_count >= 2


def test_nav2_goal_and_cancel_responses_have_finite_waits():
    navigator_path = (
        Path(__file__).resolve().parents[1] /
        "robot_server" / "robot_navigator.py")
    text = navigator_path.read_text(encoding="utf-8")

    assert "_wait_for_future(future, timeout_sec=timeout_sec)" in text
    assert "future.add_done_callback(self._cancel_late_goal)" in text
    assert "end = time.monotonic() + 2.0" in text


def test_idle_accepts_go_home_with_unreported_result_and_preserves_it(tmp_path):
    server = FakeServer((0.0, 0.0, 0.0))
    server.state = RobotState.IDLE
    server.state_dir_path = str(tmp_path)
    manager = NavigationTaskManager(server, RobotState, TaskResult)
    old = {
        "task_id": "cloud-task", "attempt_id": "old-attempt",
        "task_kind": "NAVIGATION", "status": "SUCCEEDED",
        "acknowledged": False,
    }
    manager._task_result = dict(old)
    manager._persist_task_result(old)

    assert manager.request_allowed()
    assert manager._claim_task({"task_kind": "RETURN_HOME"})
    assert manager.get_pending_task_results() == [old]
    assert manager.get_task_result()["status"] == "RUNNING"

    restored = NavigationTaskManager(server, RobotState, TaskResult)
    assert restored.get_pending_task_results() == [old]
    assert restored.acknowledge_task_result("old-attempt")
    assert restored.get_pending_task_results() == []


def test_restart_without_attempt_id_is_not_left_unacknowledged(tmp_path):
    server = FakeServer((0.0, 0.0, 0.0))
    server.state_dir_path = str(tmp_path)
    manager = NavigationTaskManager(server, RobotState, TaskResult)
    running = {
        "task_kind": "RETURN_HOME", "status": "RUNNING",
        "attempt_id": None, "task_id": None, "acknowledged": True,
    }
    manager._persist_task_result(running)

    restored = NavigationTaskManager(server, RobotState, TaskResult)
    result = restored.get_task_result()
    assert result["status"] == "INTERRUPTED"
    assert result["reason_code"] == "PROCESS_RESTARTED"
    assert result["acknowledged"] is True
    assert restored.get_pending_task_results() == []


def test_pending_without_attempt_id_is_dropped_on_load(tmp_path):
    server = FakeServer((0.0, 0.0, 0.0))
    server.state_dir_path = str(tmp_path)
    manager = NavigationTaskManager(server, RobotState, TaskResult)
    blocked = {
        "task_kind": "RETURN_HOME", "status": "INTERRUPTED",
        "attempt_id": None, "task_id": None, "acknowledged": False,
        "reason_code": "PROCESS_RESTARTED",
    }
    real = {
        "task_id": "task", "attempt_id": "attempt-1", "status": "INTERRUPTED",
        "acknowledged": False, "task_kind": "NAVIGATION",
    }
    current = {
        "task_id": "current", "attempt_id": "current-attempt",
        "status": "SUCCEEDED", "acknowledged": True,
    }
    manager._pending_task_results = [blocked, real]
    manager._persist_task_result(current)

    restored = NavigationTaskManager(server, RobotState, TaskResult)
    assert restored.get_pending_task_results() == [real]
    reloaded = NavigationTaskManager(server, RobotState, TaskResult)
    assert reloaded.get_pending_task_results() == [real]


def test_task_remains_busy_until_cleanup_finishes():
    manager = make_manager((0.0, 0.0, 0.0))
    cleanup_started = threading.Event()
    cleanup_release = threading.Event()

    def block_cleanup():
        cleanup_started.set()
        assert cleanup_release.wait(timeout=2.0)

    manager.server._stop_bag_record = block_cleanup

    assert manager.start_single({"x": 0.0, "y": 0.0, "theta": 0.0})
    assert cleanup_started.wait(timeout=2.0)
    assert manager.active.is_set()
    assert not manager.request_allowed()

    cleanup_release.set()
    manager.nav_thread.join(timeout=2.0)

    assert not manager.nav_thread.is_alive()
    assert not manager.active.is_set()
    assert manager.request_allowed()


def test_nav2_goal_starts_only_after_dock_departure_succeeds():
    manager = make_manager((1.0, 2.0, 0.3))
    events = []
    original_go_to_pose = manager.server.navigator.goToPoseByPoint

    manager.server._ensure_undocked = lambda: events.append("departure") or True

    def record_goal(*args, **kwargs):
        events.append("nav2")
        return original_go_to_pose(*args, **kwargs)

    manager.server.navigator.goToPoseByPoint = record_goal

    manager.run_navigation_task(
        "SINGLE", {"x": 1.0, "y": 2.0, "theta": 0.3})

    assert events[:2] == ["departure", "nav2"]


def test_dock_departure_pose_failure_always_stops_robot(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    poses = iter(((0.0, 0.0, 0.0), (0.10, 0.0, 0.0), None))
    manager._get_latest_odom_pose = lambda max_age=None: next(poses)
    task_module = sys.modules[NavigationTaskManager.__module__]
    monkeypatch.setattr(task_module, "time", types.SimpleNamespace(
        time=lambda: 0.0,
        monotonic=lambda: 100.0,
        sleep=lambda _duration: None))

    assert not manager._direct_forward(
        0.45, 0.10, "Dock safety clearance",
        completion_distance=0.20, timeout_enabled=False, use_odom=True)
    assert [message.linear.x for message in manager.server.cmd_vel_pub.messages] == [
        0.10, 0.0, 0.0, 0.0]


def test_dock_departure_missing_start_pose_stops_robot():
    manager = make_manager((0.0, 0.0, 0.0))
    manager._get_latest_odom_pose = lambda max_age=None: None

    assert not manager._direct_forward(
        0.45, 0.10, "Dock safety clearance",
        completion_distance=0.20, timeout_enabled=False, use_odom=True)
    assert [message.linear.x for message in manager.server.cmd_vel_pub.messages] == [
        0.0, 0.0, 0.0]


def test_dock_departure_rejects_stale_odom():
    get_odom_pose = load_http_server_method(
        "_get_latest_odom_pose",
        time=types.SimpleNamespace(monotonic=lambda: 10.0, time=lambda: 10.0))
    msg = types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=9, nanosec=700_000_000)),
        pose=types.SimpleNamespace(pose=types.SimpleNamespace(
            position=types.SimpleNamespace(x=1.0, y=2.0))))
    server = types.SimpleNamespace(
        _odom_lock=threading.Lock(),
        _latest_odom=msg,
        _latest_odom_time=9.0,
        _yaw_from_odom=lambda _msg: 0.3)

    assert get_odom_pose(server, max_age=0.5) is None
    server._latest_odom_time = 9.7
    assert get_odom_pose(server, max_age=0.5) == (1.0, 2.0, 0.3)
    msg.header.stamp.sec = 8
    assert get_odom_pose(server, max_age=0.5) is None


def test_queue_direct_backup_scan_guard_is_fail_closed(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    server = manager.server
    task_module = sys.modules[NavigationTaskManager.__module__]
    monkeypatch.setattr(task_module.time, "monotonic", lambda: 100.0)

    server._last_scan = make_full_scan()
    server._last_scan_monotonic = 99.9
    server._scan_generation = 1

    safe, reason, _ = manager._queue_escape_backup_safety(0.20)
    assert safe and reason == "clear"

    server._last_scan_monotonic = 99.0
    assert manager._queue_escape_backup_safety(0.20)[1] == "scan_stale"

    server._last_scan = make_full_scan(obstacle=(-0.40, 0.0))
    server._last_scan_monotonic = 99.9
    assert manager._queue_escape_backup_safety(0.20)[1].startswith(
        "rear_scan_blocked")


def test_queue_direct_backup_stops_when_sensor_guard_changes(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.queue_stuck_backup_timeout = 10.0
    manager._get_latest_odom_pose = lambda max_age=None: (0.0, 0.0, 0.0)
    monkeypatch.setattr(manager, "_wait_queue_escape_backup_precheck", lambda _distance: True)
    checks = iter(((True, "clear", 1), (False, "rear_scan_blocked", 2)))
    monkeypatch.setattr(manager, "_queue_escape_backup_safety", lambda _distance: next(checks))
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    assert not manager._run_queue_direct_backup(0.20, 0.035, "test escape")
    assert [message.linear.x for message in manager.server.cmd_vel_pub.messages] == [
        0.0, 0.0, 0.0, -0.035, 0.0, 0.0, 0.0]


def test_dock_departure_ignores_stale_charge_signal():
    is_charge_active = load_http_server_method(
        "_is_charge_signal_active",
        time=types.SimpleNamespace(monotonic=lambda: 10.0, time=lambda: 10.0))
    server = types.SimpleNamespace(
        _charge_signal_lock=threading.Lock(),
        _charge_signal_active=True,
        _charge_signal_time=7.0)

    assert not is_charge_active(server, max_age=2.0)
    assert is_charge_active(server)  # Persistent status remains available elsewhere.
    server._charge_signal_time = 9.0
    assert is_charge_active(server, max_age=2.0)


def test_charge_signal_status_preserves_unknown():
    charge_status = load_http_server_method("_charge_signal_status")
    server = types.SimpleNamespace(
        _charge_signal_lock=threading.Lock(),
        _charge_signal_active=None)

    assert charge_status(server) is None


def test_navigation_does_not_take_over_active_auto_docking_departure():
    ensure_undocked = load_http_server_method(
        "_ensure_undocked",
        logger=types.SimpleNamespace(
            info=lambda *_args: None,
            warning=lambda *_args: None,
            error=lambda *_args: None))

    class FakeDockingClient:
        def __init__(self):
            self.calls = 0

        def get_status(self):
            self.calls += 1
            return "LEAVE_CHARGER"

    docking_client = FakeDockingClient()
    server = types.SimpleNamespace(docking_client=docking_client)

    assert not ensure_undocked(server)
    assert docking_client.calls == 1


def test_dock_departure_clamps_completion_to_forty_five_cm():
    charge_max_ages = []
    direct_calls = []
    ensure_undocked = load_http_server_method(
        "_ensure_undocked",
        DOCK_CLEARANCE_CHARGE_SIGNAL_MAX_AGE=2.0,
        DOCK_CLEARANCE_MIN_DISTANCE=0.60,
        DOCK_CLEARANCE_MAX_DISTANCE=0.45,
        DOCK_CLEARANCE_SPEED=0.10,
        LEAVE_CHARGER_DISPLAY_SEC=2.0,
        RobotState=RobotState,
        time=types.SimpleNamespace(time=lambda: 100.0),
        logger=types.SimpleNamespace(
            info=lambda *_args: None,
            warning=lambda *_args: None,
            error=lambda *_args: None))
    server = types.SimpleNamespace(
        docking_client=types.SimpleNamespace(get_status=lambda: "CHARGING"),
        queue_departure_distance=0.80,
        _leaving_charger_display_until=0.0,
        _charge_signal_lock=threading.Lock(),
        _dock_departure_pending=False,
        _is_charge_signal_active=lambda max_age=None: (
            charge_max_ages.append(max_age) or True),
        _dock_clearance_fallback_required=lambda: False,
        _set_state=lambda _state: None,
        _direct_forward=lambda *args, **kwargs: (
            direct_calls.append((args, kwargs)) or True))

    assert ensure_undocked(server)
    assert charge_max_ages == [2.0]
    assert len(direct_calls) == 1
    args, kwargs = direct_calls[0]
    assert args[:2] == (0.45, 0.10)
    assert kwargs == {
        "completion_distance": 0.45,
        "timeout_enabled": False,
        "use_odom": True,
    }


def test_startup_unknown_charge_forces_verified_departure_and_keeps_tag0_fallback():
    direct_results = iter((True, True))
    direct_calls = []
    near_dock = [False]
    ensure_undocked = load_http_server_method(
        "_ensure_undocked",
        DOCK_CLEARANCE_CHARGE_SIGNAL_MAX_AGE=2.0,
        DOCK_CLEARANCE_MIN_DISTANCE=0.20,
        DOCK_CLEARANCE_MAX_DISTANCE=0.45,
        DOCK_CLEARANCE_SPEED=0.10,
        LEAVE_CHARGER_DISPLAY_SEC=2.0,
        RobotState=RobotState,
        time=types.SimpleNamespace(time=lambda: 100.0),
        logger=types.SimpleNamespace(
            info=lambda *_args: None,
            warning=lambda *_args: None,
            error=lambda *_args: None))
    server = types.SimpleNamespace(
        docking_client=types.SimpleNamespace(get_status=lambda: "IDLE"),
        queue_departure_distance=0.45,
        _leaving_charger_display_until=0.0,
        _charge_signal_lock=threading.Lock(),
        _dock_departure_pending=True,
        _is_charge_signal_active=lambda max_age=None: False,
        _dock_clearance_fallback_required=lambda: near_dock[0],
        _set_state=lambda _state: None,
        _direct_forward=lambda *args, **kwargs: (
            direct_calls.append((args, kwargs)) or next(direct_results)))

    assert ensure_undocked(server)
    assert not server._dock_departure_pending
    assert len(direct_calls) == 1

    assert ensure_undocked(server)
    assert len(direct_calls) == 1

    near_dock[0] = True
    assert ensure_undocked(server)
    assert len(direct_calls) == 2


def test_failed_startup_departure_remains_pending():
    ensure_undocked = load_http_server_method(
        "_ensure_undocked",
        DOCK_CLEARANCE_CHARGE_SIGNAL_MAX_AGE=2.0,
        DOCK_CLEARANCE_MIN_DISTANCE=0.20,
        DOCK_CLEARANCE_MAX_DISTANCE=0.45,
        DOCK_CLEARANCE_SPEED=0.10,
        LEAVE_CHARGER_DISPLAY_SEC=2.0,
        RobotState=RobotState,
        time=types.SimpleNamespace(time=lambda: 100.0),
        logger=types.SimpleNamespace(
            info=lambda *_args: None,
            warning=lambda *_args: None,
            error=lambda *_args: None))
    server = types.SimpleNamespace(
        docking_client=types.SimpleNamespace(get_status=lambda: "IDLE"),
        queue_departure_distance=0.45,
        _leaving_charger_display_until=0.0,
        _charge_signal_lock=threading.Lock(),
        _dock_departure_pending=True,
        _is_charge_signal_active=lambda max_age=None: False,
        _dock_clearance_fallback_required=lambda: False,
        _set_state=lambda _state: None,
        _direct_forward=lambda *_args, **_kwargs: False)

    assert not ensure_undocked(server)
    assert server._dock_departure_pending


def test_dock_departure_policy_uses_twenty_cm_without_timeout():
    server_path = HTTP_SERVER_PATH
    text = server_path.read_text(encoding="utf-8")
    body = text.split("def _ensure_undocked", 1)[1].split("\n    def ", 1)[0]

    assert 'ROBOT_DOCK_CLEARANCE_MIN_DISTANCE", "0.20"' in text
    assert 'ROBOT_DOCK_CLEARANCE_MAX_DISTANCE", "0.45"' in text
    assert 'ROBOT_DOCK_CLEARANCE_CHARGE_SIGNAL_MAX_AGE", "2.0"' in text
    assert "completion_distance=completion_distance" in body
    assert "timeout_enabled=False" in body
    assert "use_odom=True" in body
    assert 'docking_status == "LEAVE_CHARGER"' in body
    assert "self.docking_client.leave_charger()" not in body

    site_config = (
        Path(__file__).resolve().parents[2] /
        "slam_control" / "config" / "robot_site.env.sh"
    ).read_text(encoding="utf-8")
    assert 'ROBOT_DOCK_CLEARANCE_MIN_DISTANCE:=0.20' in site_config
    assert 'ROBOT_DOCK_CLEARANCE_MAX_DISTANCE:=0.45' in site_config


def test_home_pose_is_not_appended_as_queue_waypoint():
    manager = make_manager((0.0, 0.0, 0.0))

    waypoints = manager._prepare_queue_waypoints({
        "waypoints": [{"x": 1.0, "y": 0.0, "theta": 0.0, "tag": "tag_1"}],
        "home_pose": {"x": 0.25, "y": 0.08, "theta": math.pi},
    })

    assert len(waypoints) == 1
    assert waypoints[-1]["tag"] == "tag_1"


def test_queue_success_continues_directly_into_go_home_docking(monkeypatch):
    manager = make_manager((1.0, 0.0, 0.0))
    home_pose = {"x": 0.25, "y": 0.08, "theta": math.pi}
    waypoint = {"x": 1.0, "y": 0.0, "theta": 0.0, "tag": "tag_1"}
    docking_calls = []

    monkeypatch.setattr(manager, "_prepare_queue_waypoints", lambda _data: [waypoint])
    monkeypatch.setattr(
        manager, "_run_queue_waypoints_sequentially", lambda _waypoints: TaskResult.SUCCEEDED)
    monkeypatch.setattr(manager, "_maybe_refine_queue_final_waypoint", lambda _waypoint: None)
    monkeypatch.setattr(
        manager,
        "_complete_go_home_docking",
        lambda pose: docking_calls.append(pose) or TaskResult.SUCCEEDED,
        raising=False)

    manager.run_navigation_task(
        "WAYPOINTS",
        {"waypoints": [waypoint], "home_pose": home_pose})

    assert docking_calls == [home_pose]
    assert manager.server.finished[-1] == (TaskResult.SUCCEEDED, "WAYPOINTS")


def test_queue_failure_does_not_start_go_home_docking(monkeypatch):
    manager = make_manager((1.0, 0.0, 0.0))
    home_pose = {"x": 0.25, "y": 0.08, "theta": math.pi}
    waypoint = {"x": 1.0, "y": 0.0, "theta": 0.0, "tag": "tag_1"}
    docking_calls = []

    monkeypatch.setattr(manager, "_prepare_queue_waypoints", lambda _data: [waypoint])
    monkeypatch.setattr(
        manager, "_run_queue_waypoints_sequentially", lambda _waypoints: TaskResult.FAILED)
    monkeypatch.setattr(
        manager,
        "_complete_go_home_docking",
        lambda pose: docking_calls.append(pose) or TaskResult.SUCCEEDED,
        raising=False)

    manager.run_navigation_task(
        "WAYPOINTS",
        {"waypoints": [waypoint], "home_pose": home_pose})

    assert docking_calls == []
    assert manager.server.finished[-1] == (TaskResult.FAILED, "WAYPOINTS")


def test_complete_go_home_docking_waits_for_charging(monkeypatch):
    manager = make_manager((0.25, 0.08, math.pi))
    home_pose = {"x": 0.25, "y": 0.08, "theta": math.pi}
    docking_calls = []
    manager.server.charge_signal_active = True
    statuses = iter(("CHARGING", "FAILED", "SEARCH_ARUCO", "CHARGING"))
    manager.server.docking_client = types.SimpleNamespace(
        start_docking=lambda: docking_calls.append("start") or True,
        get_status=lambda: next(statuses),
    )

    monkeypatch.setattr(
        manager, "_prepare_home_docking_pose", lambda _pose, **_kw: TaskResult.SUCCEEDED)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    result = manager._complete_go_home_docking(home_pose)

    assert result == TaskResult.SUCCEEDED
    assert docking_calls == ["start"]
    assert manager.server.state == RobotState.CHARGING
    assert manager.server.docking_bypass is False


def test_complete_go_home_docking_accepts_failure_only_after_active_state(monkeypatch):
    manager = make_manager((0.25, 0.08, math.pi))
    home_pose = {"x": 0.25, "y": 0.08, "theta": math.pi}
    statuses = iter(("CHARGING", "FAILED", "SEARCH_ARUCO", "FAILED"))
    manager.server.docking_client = types.SimpleNamespace(
        start_docking=lambda: True, cancel_docking=lambda: True,
        get_status=lambda: next(statuses),
    )

    monkeypatch.setattr(
        manager, "_prepare_home_docking_pose", lambda _pose, **_kw: TaskResult.SUCCEEDED)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    assert manager._complete_go_home_docking(home_pose) == TaskResult.FAILED
    manager._finish_task_result(TaskResult.FAILED, "GO_HOME", {"task_id": "task-1"})
    assert manager.get_task_result()["reason_code"] == "DOCK_ARUCO_SEARCH_TIMEOUT"
    assert manager.server.state == RobotState.DOCKING
    assert manager.server.docking_bypass is False


def test_aruco_timeout_runs_measured_laser_fallback(monkeypatch):
    manager = make_manager((0.25, 0.08, math.pi))
    home_pose = {"x": 0.25, "y": 0.08, "theta": math.pi}
    canceled = []
    manager.server.home_dock_laser_fallback_enabled = True
    manager.server.docking_client = types.SimpleNamespace(
        start_docking=lambda: True,
        cancel_docking=lambda: canceled.append(True) or True,
        get_status=iter(("SEARCH_ARUCO", "FAILED")).__next__,
    )
    monkeypatch.setattr(
        manager, "_prepare_home_docking_pose",
        lambda _pose: TaskResult.SUCCEEDED)
    monkeypatch.setattr(manager, "_run_laser_dock_fallback", lambda _pose: "charging")
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    assert manager._complete_go_home_docking(home_pose) == TaskResult.SUCCEEDED
    assert canceled == [True]
    assert manager.server.state == RobotState.CHARGING


def test_failed_laser_fallback_returns_specific_terminal_error(monkeypatch):
    manager = make_manager((0.25, 0.08, math.pi))
    manager.server.home_dock_laser_fallback_enabled = True
    manager.server.docking_client = types.SimpleNamespace(
        start_docking=lambda: True,
        cancel_docking=lambda: True,
        get_status=iter(("SEARCH_ARUCO", "FAILED")).__next__,
    )
    monkeypatch.setattr(
        manager, "_prepare_home_docking_pose",
        lambda _pose: TaskResult.SUCCEEDED)
    monkeypatch.setattr(manager, "_run_laser_dock_fallback", lambda _pose: "failed")
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    assert manager._complete_go_home_docking(
        {"x": 0.25, "y": 0.08, "theta": math.pi}) == TaskResult.FAILED
    assert manager._go_home_failure[0] == "DOCK_LASER_FALLBACK_FAILED"


def test_laser_dock_distance_uses_multiframe_median_and_rear_offset(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.home_dock_laser_rear_contact_offset = 0.24
    manager.server.home_dock_laser_max_reverse_distance = 0.80
    samples = iter(((0.49, 1), (0.50, 2), (0.51, 3), (0.50, 4), (0.52, 5)))
    monkeypatch.setattr(manager, "_laser_dock_scan_distance", lambda: next(samples))
    monkeypatch.setattr(manager, "_stop_direct_cmd", lambda: None)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    assert manager._measure_laser_dock_reverse_distance(
        "test laser measurement") == pytest_approx(0.26)


def test_laser_fallback_aligns_measures_turns_then_reverses(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.home_dock_back_in_yaw_tolerance = 0.05
    manager.server.home_dock_back_in_align_timeout = 8.0
    manager.server.home_dock_back_in_align_min_speed = 0.04
    manager.server.home_dock_back_in_align_max_speed = 0.22
    pose = {"x": 0.25, "y": 0.08, "theta": math.pi}
    frozen = {"x": 1.0, "y": 2.0, "theta": 0.4, "_frame": "odom"}
    events = []
    monkeypatch.setattr(
        manager, "_prepare_laser_dock_tag0",
        lambda value, label: events.append(("align", value, label)) or True)
    monkeypatch.setattr(
        manager, "_measure_laser_dock_reverse_distance",
        lambda label: events.append(("measure", label)) or 0.31)
    monkeypatch.setattr(
        manager, "_direct_align_yaw",
        lambda *args, **kwargs: events.append(("turn", args, kwargs)) or True)
    monkeypatch.setattr(
        manager, "_freeze_home_dock_pose_in_odom",
        lambda value: events.append(("freeze", value)) or frozen)
    monkeypatch.setattr(
        manager, "_reverse_laser_dock_until_charge",
        lambda *args: events.append(("reverse", args)) or True)

    assert manager._run_laser_dock_fallback(pose) == "charging"
    assert [event[0] for event in events] == [
        "align", "measure", "turn", "freeze", "reverse"]
    assert events[-1][1][-1] == pytest_approx(0.31)


def test_laser_fallback_reverses_when_measurement_missing(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.home_dock_back_in_yaw_tolerance = 0.05
    manager.server.home_dock_back_in_align_timeout = 8.0
    manager.server.home_dock_back_in_align_min_speed = 0.04
    manager.server.home_dock_back_in_align_max_speed = 0.22
    pose = {"x": 0.25, "y": 0.08, "theta": math.pi}
    frozen = {"x": 1.0, "y": 2.0, "theta": 0.4, "_frame": "odom"}
    events = []
    monkeypatch.setattr(
        manager, "_prepare_laser_dock_tag0",
        lambda value, label: events.append(("align", value, label)) or True)
    monkeypatch.setattr(
        manager, "_measure_laser_dock_reverse_distance",
        lambda label: events.append(("measure", label)) or None)
    monkeypatch.setattr(
        manager, "_direct_align_yaw",
        lambda *args, **kwargs: events.append(("turn", args, kwargs)) or True)
    monkeypatch.setattr(
        manager, "_freeze_home_dock_pose_in_odom",
        lambda value: events.append(("freeze", value)) or frozen)
    monkeypatch.setattr(
        manager, "_reverse_laser_dock_until_charge",
        lambda *args: events.append(("reverse", args)) or True)

    assert manager._run_laser_dock_fallback(pose) == "charging"
    assert [event[0] for event in events] == [
        "align", "measure", "turn", "freeze", "reverse"]
    assert events[-1][1][-1] is None


def _laser_reverse_limits(manager):
    manager.server.home_dock_laser_reverse_speed = 0.025
    manager.server.home_dock_laser_max_reverse_distance = 0.80
    manager.server.home_dock_laser_contact_creep_distance = 0.05
    manager.server.home_dock_laser_contact_creep_speed = 0.01
    manager.server.home_dock_laser_charge_confirm_sec = 0.0
    manager.server.home_dock_laser_lateral_abort = 0.05
    manager.server.home_dock_laser_stall_window_sec = 2.0
    manager.server.home_dock_laser_stall_min_progress = 0.01
    manager.server.home_dock_laser_yaw_hold_gain = 0.35
    manager.server.home_dock_laser_lateral_hold_gain = 0.60
    manager.server.home_dock_laser_angular_max = 0.05


def test_laser_reverse_continues_past_hard_distance_until_charge(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    _laser_reverse_limits(manager)
    # Old stop was min(0.80, 0.30 + 0.05) = 0.35. Reverse must pass that and 0.80.
    poses = ((0.0, 0.0, 0.0), (0.20, 0.0, 0.0), (0.50, 0.0, 0.0), (0.95, 0.0, 0.0))
    commands = []
    reads = {"n": 0}

    def odom(**_kwargs):
        return poses[min(reads["n"], len(poses) - 1)]

    def publish(*args, **_kwargs):
        commands.append((args, poses[min(reads["n"], len(poses) - 1)][0]))
        reads["n"] += 1
        if reads["n"] >= len(poses):
            manager.server.charge_signal_active = True

    monkeypatch.setattr(manager, "_get_latest_odom_pose", odom, raising=False)
    monkeypatch.setattr(manager, "_laser_dock_amcl_sample", lambda: None)
    monkeypatch.setattr(manager, "_publish_direct_cmd", publish)
    monkeypatch.setattr(manager, "_stop_direct_cmd", lambda: None)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    assert manager._reverse_laser_dock_until_charge(
        "test measured reverse", 0.0,
        {"x": 0.0, "y": 0.0, "theta": 0.0}, 0.30) is True
    assert [item[1] for item in commands] == [0.0, 0.20, 0.50, 0.95]
    assert commands[0][0][0] == pytest_approx(-0.025)
    assert commands[1][0][0] == pytest_approx(-0.025)
    assert commands[2][0][0] == pytest_approx(-0.01)
    assert commands[3][0][0] == pytest_approx(-0.01)


def test_laser_reverse_starts_despite_centerline_offset(monkeypatch):
    manager = make_manager((0.0, 0.087, 0.0))
    _laser_reverse_limits(manager)
    commands = []

    def publish(*args, **_kwargs):
        commands.append(args)
        manager.server.charge_signal_active = True

    monkeypatch.setattr(
        manager, "_get_latest_odom_pose",
        lambda **_kwargs: (0.0, 0.087, 0.0),
        raising=False)
    monkeypatch.setattr(manager, "_laser_dock_amcl_sample", lambda: None)
    monkeypatch.setattr(manager, "_publish_direct_cmd", publish)
    monkeypatch.setattr(manager, "_stop_direct_cmd", lambda: None)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    assert manager._reverse_laser_dock_until_charge(
        "test offset reverse", 0.0,
        {"x": 0.0, "y": 0.0, "theta": 0.0}, 0.30) is True
    assert commands
    assert commands[0][0] < 0.0


def test_laser_reverse_continues_when_amcl_missing_or_stalled(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    _laser_reverse_limits(manager)
    now = [0.0]
    step = {"n": 0}
    commands = []

    def odom(**_kwargs):
        if step["n"] < 2:
            return None
        return (0.40 * (step["n"] - 2), 0.0, 0.0)

    def amcl():
        if step["n"] < 2:
            return None
        return (0.0, 0.0)

    def publish(*args, **_kwargs):
        pose_x = None if step["n"] < 2 else 0.40 * (step["n"] - 2)
        commands.append((args[0], now[0], pose_x))
        step["n"] += 1
        if step["n"] >= 8:
            manager.server.charge_signal_active = True

    monkeypatch.setattr(manager, "_get_latest_odom_pose", odom, raising=False)
    monkeypatch.setattr(manager, "_laser_dock_amcl_sample", amcl)
    monkeypatch.setattr(manager, "_publish_direct_cmd", publish)
    monkeypatch.setattr(manager, "_stop_direct_cmd", lambda: None)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.monotonic", lambda: now[0])
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep",
        lambda _duration: now.__setitem__(0, now[0] + 0.5))

    assert manager._reverse_laser_dock_until_charge(
        "test laser stall", 0.0,
        {"x": 0.0, "y": 0.0, "theta": 0.0}, 0.30) is True
    assert len(commands) >= 8
    assert all(linear < 0.0 for linear, _stamp, _pose in commands)
    assert commands[0][2] is None
    assert commands[1][2] is None
    assert any(pose is not None and pose >= 0.90 for _linear, _stamp, pose in commands)
    assert any(stamp >= 2.0 for _linear, stamp, _pose in commands)


def test_laser_reverse_cancel_returns_none(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    _laser_reverse_limits(manager)
    manager._cancel_requested.set()
    commands = []
    monkeypatch.setattr(
        manager, "_publish_direct_cmd",
        lambda *args, **_kwargs: commands.append(args))
    monkeypatch.setattr(manager, "_stop_direct_cmd", lambda: None)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    assert manager._reverse_laser_dock_until_charge(
        "test laser cancel", 0.0,
        {"x": 0.0, "y": 0.0, "theta": 0.0}, 0.30) is None
    assert commands == []


def test_laser_tag0_convergence_uses_residual_errors(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.home_dock_laser_tag_xy_tolerance = 0.02
    manager.server.home_dock_laser_tag_yaw_tolerance = 0.025
    manager.server.home_dock_laser_tag_step = 0.20
    manager.server.home_dock_laser_tag_timeout = 90.0
    manager.server.home_dock_direct_control_radius = 1.20
    manager.server.home_dock_back_in_align_timeout = 8.0
    manager.server.home_dock_back_in_align_min_speed = 0.04
    manager.server.home_dock_back_in_align_max_speed = 0.22
    poses = iter((
        (0.0, 0.0, 0.0),
        (0.19, 0.0, 0.0),
    ))
    moves = []
    monkeypatch.setattr(manager.navigator, "getCurrentPose", lambda: next(poses))
    monkeypatch.setattr(
        manager, "_align_home_dock_lateral", lambda *_args, **_kwargs: True)
    monkeypatch.setattr(manager, "_direct_align_yaw", lambda *_args, **_kwargs: True)
    monkeypatch.setattr(
        manager, "_direct_drive_distance",
        lambda distance, speed, label, **kwargs:
            moves.append((distance, speed, label, kwargs)) or True)
    monkeypatch.setattr(manager, "_stop_direct_cmd", lambda: None)

    assert manager._prepare_laser_dock_tag0(
        {"x": 0.20, "y": 0.0, "theta": 0.0}, "test strict tag0")
    assert moves[0][0] == pytest_approx(0.20)
    assert moves[0][3]["completion_distance"] == pytest_approx(0.19)


def legacy_blind_fallback_stops_after_configured_attempts_and_retreats(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.home_dock_blind_max_attempts = 3
    manager.server.home_dock_blind_lateral_offset = 0.03
    manager.server.home_dock_blind_retry_retreat = 0.20
    manager.server.home_dock_back_in_direct_timeout = 8.0
    targets = []
    retreats = []
    monkeypatch.setattr(
        manager, "_get_latest_odom_pose", lambda **_kwargs: None,
        raising=False)
    monkeypatch.setattr(
        manager, "_prepare_blind_dock_staging",
        lambda pose, _label: targets.append(pose) or True)
    monkeypatch.setattr(
        manager, "_blind_reverse_until_charge",
        lambda _label, _target_yaw, _target_pose: False)
    monkeypatch.setattr(
        manager, "_direct_forward",
        lambda distance, speed, label, **kwargs:
            retreats.append((distance, speed, label, kwargs)) or True)

    result = manager._run_blind_dock_fallback(
        {"x": 1.0, "y": 2.0, "theta": 0.0, "_frame": "odom"})

    assert result == "failed"
    assert [pose["y"] for pose in targets] == [2.0, 2.03, 1.97]
    assert len(retreats) == 3
    assert all(item[0] == pytest_approx(0.20) for item in retreats)


def legacy_blind_fallback_prioritizes_lateral_correction_and_continues(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.home_dock_blind_max_attempts = 3
    manager.server.home_dock_blind_lateral_offset = 0.03
    targets = []
    prepare_results = iter((False, True))
    monkeypatch.setattr(
        manager, "_get_latest_odom_pose", lambda **_kwargs: (0.0, 0.08, 0.0),
        raising=False)
    monkeypatch.setattr(
        manager, "_prepare_blind_dock_staging",
        lambda pose, _label: targets.append(pose) or next(prepare_results))
    monkeypatch.setattr(
        manager, "_blind_reverse_until_charge",
        lambda _label, _target_yaw, _target_pose: True)

    result = manager._run_blind_dock_fallback(
        {"x": 0.0, "y": 0.0, "theta": 0.0, "_frame": "odom"})

    assert result == "charging"
    assert [pose["y"] for pose in targets] == [0.03, 0.0]


def legacy_blind_fallback_does_not_retry_after_stall(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.home_dock_blind_max_attempts = 3
    manager.server.home_dock_blind_lateral_offset = 0.03
    targets = []
    retreats = []
    monkeypatch.setattr(
        manager, "_get_latest_odom_pose", lambda **_kwargs: None,
        raising=False)
    monkeypatch.setattr(
        manager, "_prepare_blind_dock_staging",
        lambda pose, _label: targets.append(pose) or True)
    monkeypatch.setattr(
        manager, "_blind_reverse_until_charge",
        lambda _label, _target_yaw, _target_pose: "stalled")
    monkeypatch.setattr(
        manager, "_direct_forward",
        lambda *_args, **_kwargs: retreats.append(True) or True)

    assert manager._run_blind_dock_fallback(
        {"x": 0.0, "y": 0.0, "theta": 0.0}) == "failed"
    assert len(targets) == 1
    assert retreats == []


def legacy_blind_reverse_stops_at_distance_limit(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.home_dock_back_in_standoff = 0.30
    manager.server.home_dock_back_in_standoff_tolerance = 0.05
    manager.server.home_dock_blind_contact_longitudinal = 0.0
    manager.server.home_dock_direct_control_radius = 1.20
    manager.server.home_dock_blind_reverse_timeout = 22.0
    manager.server.home_dock_blind_reverse_distance = 0.40
    manager.server.home_dock_blind_reverse_speed = 0.025
    manager.server.home_dock_blind_contact_creep_distance = 0.0
    manager.server.home_dock_blind_contact_creep_speed = 0.015
    manager.server.home_dock_blind_yaw_hold_gain = 0.35
    manager.server.home_dock_blind_lateral_hold_gain = 0.60
    manager.server.home_dock_blind_angular_max = 0.05
    manager.server.home_dock_blind_charge_confirm_sec = 1.0
    poses = iter(((0.0, 0.0, 0.0), (0.10, 0.0, 0.0), (0.40, 0.0, 0.0)))
    commands = []
    stops = []
    monkeypatch.setattr(
        manager, "_get_latest_odom_pose", lambda **_kwargs: next(poses),
        raising=False)
    monkeypatch.setattr(manager, "_publish_direct_cmd", lambda x=0.0, y=0.0: commands.append((x, y)))
    monkeypatch.setattr(manager, "_stop_direct_cmd", lambda: stops.append(True))
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    assert manager._blind_reverse_until_charge(
        "test blind reverse", 0.0,
        {"x": 0.0, "y": 0.0, "theta": 0.0}) is False
    assert commands == [(-0.025, 0.0)]
    assert stops


def legacy_blind_reverse_reaches_calibrated_contact_limit(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.home_dock_back_in_standoff = 0.45
    manager.server.home_dock_back_in_standoff_tolerance = 0.05
    manager.server.home_dock_blind_contact_longitudinal = 0.27
    manager.server.home_dock_direct_control_radius = 1.20
    manager.server.home_dock_blind_reverse_timeout = 22.0
    manager.server.home_dock_blind_reverse_distance = 0.40
    manager.server.home_dock_blind_reverse_speed = 0.025
    manager.server.home_dock_blind_contact_creep_distance = 0.0
    manager.server.home_dock_blind_contact_creep_speed = 0.015
    manager.server.home_dock_blind_yaw_hold_gain = 0.35
    manager.server.home_dock_blind_lateral_hold_gain = 0.60
    manager.server.home_dock_blind_angular_max = 0.05
    manager.server.home_dock_blind_charge_confirm_sec = 1.0
    poses = iter((
        (0.0, 0.0, 0.0),
        (0.20, 0.0, 0.0),
        (0.40, 0.0, 0.0),
    ))
    commands = []
    monkeypatch.setattr(
        manager, "_get_latest_odom_pose", lambda **_kwargs: next(poses),
        raising=False)
    monkeypatch.setattr(
        manager, "_publish_direct_cmd",
        lambda x=0.0, y=0.0: commands.append((x, y)))
    monkeypatch.setattr(manager, "_stop_direct_cmd", lambda: None)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    assert manager._blind_reverse_until_charge(
        "test calibrated reverse", 0.0,
        {"x": 0.0, "y": 0.0, "theta": 0.0}) is False
    assert commands == [(-0.025, 0.0)]


def legacy_blind_reverse_creeps_after_calibrated_contact_distance(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.home_dock_back_in_standoff = 0.45
    manager.server.home_dock_back_in_standoff_tolerance = 0.05
    manager.server.home_dock_blind_contact_longitudinal = 0.27
    manager.server.home_dock_direct_control_radius = 1.20
    manager.server.home_dock_blind_reverse_timeout = 22.0
    manager.server.home_dock_blind_reverse_distance = 0.40
    manager.server.home_dock_blind_reverse_speed = 0.025
    manager.server.home_dock_blind_contact_creep_distance = 0.30
    manager.server.home_dock_blind_contact_creep_speed = 0.015
    manager.server.home_dock_blind_yaw_hold_gain = 0.35
    manager.server.home_dock_blind_lateral_hold_gain = 0.60
    manager.server.home_dock_blind_angular_max = 0.05
    manager.server.home_dock_blind_charge_confirm_sec = 1.0
    poses = iter((
        (0.0, 0.0, 0.0),
        (0.30, 0.0, 0.0),
        (0.45, 0.0, 0.0),
        (0.70, 0.0, 0.0),
    ))
    commands = []
    monkeypatch.setattr(
        manager, "_get_latest_odom_pose", lambda **_kwargs: next(poses),
        raising=False)
    monkeypatch.setattr(
        manager, "_publish_direct_cmd",
        lambda x=0.0, y=0.0: commands.append((x, y)))
    monkeypatch.setattr(manager, "_stop_direct_cmd", lambda: None)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    assert manager._blind_reverse_until_charge(
        "test contact creep", 0.0,
        {"x": 0.0, "y": 0.0, "theta": 0.0}) is False
    assert commands == [(-0.025, 0.0), (-0.015, 0.0)]


def legacy_blind_reverse_corrects_lateral_drift_toward_tag0_axis(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.home_dock_back_in_standoff_tolerance = 0.05
    manager.server.home_dock_blind_contact_longitudinal = 0.0
    manager.server.home_dock_direct_control_radius = 1.20
    manager.server.home_dock_blind_reverse_timeout = 22.0
    manager.server.home_dock_blind_reverse_distance = 0.40
    manager.server.home_dock_blind_reverse_speed = 0.025
    manager.server.home_dock_blind_contact_creep_distance = 0.0
    manager.server.home_dock_blind_contact_creep_speed = 0.015
    manager.server.home_dock_blind_yaw_hold_gain = 0.35
    manager.server.home_dock_blind_lateral_hold_gain = 0.60
    manager.server.home_dock_blind_angular_max = 0.05
    manager.server.home_dock_blind_charge_confirm_sec = 1.0
    poses = iter((
        (0.0, 0.0, math.pi),
        (0.20, 0.04, math.pi),
        (0.40, 0.0, math.pi),
    ))
    commands = []
    monkeypatch.setattr(
        manager, "_get_latest_odom_pose", lambda **_kwargs: next(poses),
        raising=False)
    monkeypatch.setattr(
        manager, "_publish_direct_cmd",
        lambda x=0.0, y=0.0: commands.append((x, y)))
    monkeypatch.setattr(manager, "_stop_direct_cmd", lambda: None)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    assert manager._blind_reverse_until_charge(
        "test lateral hold", math.pi,
        {"x": 0.0, "y": 0.0, "theta": 0.0}) is False
    assert commands == [(-0.025, -0.024)]


def legacy_blind_reverse_stops_when_lateral_error_becomes_unsafe(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.home_dock_back_in_standoff_tolerance = 0.05
    manager.server.home_dock_blind_contact_longitudinal = 0.0
    manager.server.home_dock_direct_control_radius = 1.20
    manager.server.home_dock_blind_reverse_timeout = 22.0
    manager.server.home_dock_blind_reverse_distance = 0.40
    manager.server.home_dock_blind_reverse_speed = 0.025
    manager.server.home_dock_blind_contact_creep_distance = 0.0
    manager.server.home_dock_blind_contact_creep_speed = 0.015
    manager.server.home_dock_blind_yaw_hold_gain = 0.35
    manager.server.home_dock_blind_lateral_hold_gain = 0.60
    manager.server.home_dock_blind_angular_max = 0.05
    manager.server.home_dock_blind_lateral_abort = 0.05
    manager.server.home_dock_blind_charge_confirm_sec = 1.0
    poses = iter(((0.0, 0.0, math.pi), (0.20, 0.06, math.pi)))
    commands = []
    monkeypatch.setattr(
        manager, "_get_latest_odom_pose", lambda **_kwargs: next(poses),
        raising=False)
    monkeypatch.setattr(
        manager, "_publish_direct_cmd",
        lambda x=0.0, y=0.0: commands.append((x, y)))
    monkeypatch.setattr(manager, "_stop_direct_cmd", lambda: None)

    assert manager._blind_reverse_until_charge(
        "test lateral abort", math.pi,
        {"x": 0.0, "y": 0.0, "theta": 0.0}) == "unsafe"
    assert commands == []


def legacy_blind_reverse_stops_when_amcl_reports_no_progress(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.home_dock_back_in_standoff_tolerance = 0.05
    manager.server.home_dock_blind_contact_longitudinal = 0.0
    manager.server.home_dock_direct_control_radius = 1.20
    manager.server.home_dock_blind_reverse_timeout = 22.0
    manager.server.home_dock_blind_reverse_distance = 0.40
    manager.server.home_dock_blind_reverse_speed = 0.025
    manager.server.home_dock_blind_contact_creep_distance = 0.0
    manager.server.home_dock_blind_contact_creep_speed = 0.015
    manager.server.home_dock_blind_yaw_hold_gain = 0.35
    manager.server.home_dock_blind_lateral_hold_gain = 0.60
    manager.server.home_dock_blind_angular_max = 0.05
    manager.server.home_dock_blind_lateral_abort = 0.05
    manager.server.home_dock_blind_stall_window_sec = 2.0
    manager.server.home_dock_blind_stall_min_progress = 0.01
    manager.server.home_dock_blind_amcl_max_age_sec = 1.0
    manager.server.home_dock_blind_charge_confirm_sec = 1.0
    now = [0.0]
    commands = []
    stops = []
    monkeypatch.setattr(
        manager, "_get_latest_odom_pose",
        lambda **_kwargs: (now[0] * 0.025, 0.0, 0.0),
        raising=False)
    monkeypatch.setattr(
        manager.server, "_amcl_snapshot",
        lambda: {"x": 0.0, "y": 0.0, "age_sec": 0.0},
        raising=False)
    monkeypatch.setattr(
        manager, "_publish_direct_cmd",
        lambda x=0.0, y=0.0: commands.append((x, y)))
    monkeypatch.setattr(manager, "_stop_direct_cmd", lambda: stops.append(True))
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.monotonic", lambda: now[0])
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep",
        lambda _duration: now.__setitem__(0, now[0] + 0.5))

    assert manager._blind_reverse_until_charge(
        "test wheel slip", 0.0,
        {"x": 0.0, "y": 0.0, "theta": 0.0}) == "stalled"
    assert commands
    assert stops


def legacy_blind_creep_stops_quickly_without_amcl(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.home_dock_back_in_standoff_tolerance = 0.0
    manager.server.home_dock_blind_contact_longitudinal = 0.0
    manager.server.home_dock_direct_control_radius = 1.20
    manager.server.home_dock_blind_reverse_timeout = 3.0
    manager.server.home_dock_blind_reverse_distance = 0.05
    manager.server.home_dock_blind_reverse_speed = 0.025
    manager.server.home_dock_blind_contact_creep_distance = 0.10
    manager.server.home_dock_blind_contact_creep_speed = 0.015
    manager.server.home_dock_blind_yaw_hold_gain = 0.35
    manager.server.home_dock_blind_lateral_hold_gain = 0.60
    manager.server.home_dock_blind_angular_max = 0.05
    manager.server.home_dock_blind_lateral_abort = 0.05
    manager.server.home_dock_blind_no_amcl_creep_sec = 1.0
    manager.server.home_dock_blind_charge_confirm_sec = 1.0
    now = [0.0]
    commands = []
    monkeypatch.setattr(
        manager, "_get_latest_odom_pose",
        lambda **_kwargs: (now[0] * 0.05, 0.0, 0.0),
        raising=False)
    monkeypatch.setattr(
        manager, "_publish_direct_cmd",
        lambda x=0.0, y=0.0: commands.append((x, y)))
    monkeypatch.setattr(manager, "_stop_direct_cmd", lambda: None)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.monotonic", lambda: now[0])
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep",
        lambda _duration: now.__setitem__(0, now[0] + 0.25))

    assert manager._blind_reverse_until_charge(
        "test no AMCL", 0.0,
        {"x": 0.0, "y": 0.0, "theta": 0.0}) == "unsafe"
    assert any(command[0] == -0.015 for command in commands)


def legacy_blind_staging_accepts_rounded_geometry_boundaries(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.home_dock_back_in_y_retrim_tolerance = 0.05
    manager.server.home_dock_blind_lateral_offset = 0.03
    manager.server.home_dock_back_in_y_tolerance = 0.035
    manager.server.home_dock_direct_control_radius = 1.20
    manager.server.home_dock_back_in_standoff = 0.45
    manager.server.home_dock_back_in_standoff_tolerance = 0.05
    manager.server.home_dock_back_in_yaw_tolerance = 0.05
    manager.server.home_dock_back_in_align_timeout = 8.0
    manager.server.home_dock_back_in_align_min_speed = 0.04
    manager.server.home_dock_back_in_align_max_speed = 0.22
    errors = iter((
        (-0.45, 0.0656, 0.0),
        (0.0, 0.0, 0.0),
        (0.0006, 0.0356, 0.0506),
    ))
    monkeypatch.setattr(
        manager, "_get_latest_odom_pose", lambda **_kwargs: (0.0, 0.0, 0.0),
        raising=False)
    monkeypatch.setattr(
        manager, "_home_dock_frame_error", lambda *_args: next(errors))
    monkeypatch.setattr(manager, "_align_home_dock_lateral", lambda *_args, **_kwargs: True)
    monkeypatch.setattr(manager, "_direct_align_yaw", lambda *_args, **_kwargs: True)

    assert manager._prepare_blind_dock_staging(
        {"x": 0.0, "y": 0.0, "theta": 0.0}, "test staging")


def legacy_blind_staging_moves_to_legacy_tag0_pose(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.home_dock_back_in_y_retrim_tolerance = 0.05
    manager.server.home_dock_blind_lateral_offset = 0.03
    manager.server.home_dock_back_in_y_tolerance = 0.035
    manager.server.home_dock_direct_control_radius = 1.20
    manager.server.home_dock_back_in_standoff_tolerance = 0.05
    manager.server.home_dock_back_in_yaw_tolerance = 0.05
    manager.server.home_dock_back_in_align_timeout = 8.0
    manager.server.home_dock_back_in_align_min_speed = 0.04
    manager.server.home_dock_back_in_align_max_speed = 0.22
    errors = iter((
        (-0.45, 0.0, 0.0),
        (-0.45, 0.0, 0.0),
        (0.0, 0.0, 0.0),
    ))
    moves = []
    monkeypatch.setattr(
        manager, "_get_latest_odom_pose", lambda **_kwargs: (0.0, 0.0, 0.0),
        raising=False)
    monkeypatch.setattr(
        manager, "_home_dock_frame_error", lambda *_args: next(errors))
    monkeypatch.setattr(manager, "_align_home_dock_lateral", lambda *_args, **_kwargs: True)
    monkeypatch.setattr(manager, "_direct_align_yaw", lambda *_args, **_kwargs: True)
    monkeypatch.setattr(
        manager, "_direct_backup",
        lambda distance, speed, label, **_kwargs:
            moves.append((distance, speed, label)) or True)

    assert manager._prepare_blind_dock_staging(
        {"x": 0.0, "y": 0.0, "theta": 0.0}, "test legacy staging")
    assert moves == [(pytest_approx(0.45), 0.04, "test legacy staging move toward")]


def legacy_blind_staging_reuses_lateral_alignment_beyond_old_gate(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.home_dock_back_in_y_tolerance = 0.035
    manager.server.home_dock_direct_control_radius = 1.20
    manager.server.home_dock_back_in_standoff_tolerance = 0.05
    manager.server.home_dock_back_in_yaw_tolerance = 0.05
    manager.server.home_dock_back_in_align_timeout = 8.0
    manager.server.home_dock_back_in_align_min_speed = 0.04
    manager.server.home_dock_back_in_align_max_speed = 0.22
    errors = iter((
        (-0.45, 0.075, 0.0),
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.0),
    ))
    lateral_calls = []
    monkeypatch.setattr(
        manager, "_get_latest_odom_pose", lambda **_kwargs: (0.0, 0.0, 0.0),
        raising=False)
    monkeypatch.setattr(
        manager, "_home_dock_frame_error", lambda *_args: next(errors))
    monkeypatch.setattr(
        manager, "_align_home_dock_lateral",
        lambda pose, label, **kwargs:
            lateral_calls.append((pose, label, kwargs)) or True)
    monkeypatch.setattr(manager, "_direct_align_yaw", lambda *_args, **_kwargs: True)

    pose = {"x": 0.0, "y": 0.0, "theta": 0.0}
    assert manager._prepare_blind_dock_staging(pose, "test reused lateral")
    assert lateral_calls == [
        (pose, "test reused lateral", {"use_odom": True})]


def test_charge_edge_completes_docking_after_signal_drops(monkeypatch):
    manager = make_manager((0.25, 0.08, math.pi))
    statuses = iter(("BACK_IN_CONTACT", "FAILED"))
    canceled = []
    anchors = []
    manager.server.docking_client = types.SimpleNamespace(
        start_docking=lambda: True,
        cancel_docking=lambda: canceled.append(True) or True,
        get_status=lambda: next(statuses),
    )
    manager.server._charge_contact_since = lambda _started: True
    manager.server._on_docking_charge_confirmed = (
        lambda pose: anchors.append(pose) or True)
    monkeypatch.setattr(
        manager, "_prepare_home_docking_pose",
        lambda _pose, **_kw: TaskResult.SUCCEEDED)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    result = manager._complete_go_home_docking(
        {"x": 0.25, "y": 0.08, "theta": math.pi})

    assert result == TaskResult.SUCCEEDED
    assert canceled == [True]
    assert anchors
    assert manager.server.state == RobotState.CHARGING


def test_complete_go_home_docking_rejects_transient_charging_status(monkeypatch):
    manager = make_manager((0.25, 0.08, math.pi))
    statuses = iter(("SEARCH_ARUCO", "CHARGING", "FAILED"))
    manager.server.docking_client = types.SimpleNamespace(
        start_docking=lambda: True, cancel_docking=lambda: True,
        get_status=lambda: next(statuses),
    )
    monkeypatch.setattr(
        manager, "_prepare_home_docking_pose",
        lambda _pose, **_kw: TaskResult.SUCCEEDED)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep",
        lambda _duration: None)

    result = manager._complete_go_home_docking(
        {"x": 0.25, "y": 0.08, "theta": math.pi})

    assert result == TaskResult.FAILED
    assert manager.server.state == RobotState.DOCKING


def test_home_landing_skip_yaw_flag_is_ignored_and_full_pose_finalize_runs(monkeypatch):
    manager = make_manager((0.25, 0.08, 0.0))
    calls = []

    def finalize(idx, total, x, y, yaw, tag=None):
        calls.append((idx, total, x, y, yaw, tag))
        return TaskResult.SUCCEEDED

    monkeypatch.setattr(manager, '_finalize_queue_segment_pose_impl', finalize)
    result = manager._finalize_queue_segment_pose(
        2, 2, 0.25, 0.08, math.pi, tag='__home_landing__',
        waypoint={'home_landing': True, 'skip_yaw_finalize': True})

    assert result == TaskResult.SUCCEEDED
    assert calls == [(2, 2, 0.25, 0.08, math.pi, '__home_landing__')]


def test_home_landing_skips_anchor_and_final_refine(monkeypatch):
    manager = make_manager((0.39, 0.08, 0.0))

    anchor_ok = manager._maybe_anchor_queue_segment_pose(
        2, 2, 0.25, 0.08, math.pi, tag="__home_landing__",
        waypoint={"home_landing": True, "skip_anchor": True})
    assert anchor_ok is True

    called = {"refine": 0}

    def refine(goal):
        called["refine"] += 1

    monkeypatch.setattr(manager, "_maybe_refine_queue_final_pose", refine)
    manager._maybe_refine_queue_final_waypoint({
        "x": 0.25,
        "y": 0.08,
        "theta": math.pi,
        "tag": "__home_landing__",
        "skip_final_refine": True,
    })

    assert called["refine"] == 0


def test_single_success_triggers_post_goal_self_localization(monkeypatch):
    manager = make_manager((1.0, 2.0, 0.3))

    monkeypatch.setattr(
        manager,
        "_finalize_single_goal_pose",
        lambda *args, **kwargs: TaskResult.SUCCEEDED)

    manager.run_navigation_task(
        "SINGLE",
        {"x": 1.0, "y": 2.0, "theta": 0.3})

    assert manager.server.single_self_localization_calls == [(1.0, 2.0, 0.3)]
    assert manager.server.finished[-1] == (TaskResult.SUCCEEDED, "SINGLE")


def test_single_tag_success_passes_tag_to_post_goal_self_localization(monkeypatch):
    manager = make_manager((1.0, 2.0, 0.3))

    monkeypatch.setattr(
        manager,
        "_finalize_single_goal_pose",
        lambda *args, **kwargs: TaskResult.SUCCEEDED)

    manager.run_navigation_task(
        "SINGLE",
        {"x": 1.0, "y": 2.0, "theta": 0.3, "tag": "tag_4"})

    assert manager.server.single_self_localization_calls == [(1.0, 2.0, 0.3)]
    assert manager.server.single_self_localization_tag == "tag_4"
    assert manager.server.finished[-1] == (TaskResult.SUCCEEDED, "SINGLE")


def test_position_only_goal_accepts_tag4_xy_with_opposite_yaw(monkeypatch):
    manager = make_manager((-1.398, -1.526, math.pi))
    manager.server.state = RobotState.NAVIGATING
    task_module = sys.modules[NavigationTaskManager.__module__]
    monkeypatch.setattr(task_module, "SINGLE_FINAL_STABLE_HOLD_SEC", 0.0)

    result = manager._finalize_single_goal_pose(
        -1.398, -1.526, 0.0, require_yaw=False)

    assert result == TaskResult.SUCCEEDED
    assert manager._single_goal_pose_ready_for_self_localization(
        -1.398, -1.526, 0.0, require_yaw=False)


def test_single_finalize_rejects_nav2_success_when_yaw_is_outside_tolerance(monkeypatch):
    manager = make_manager((0.06, 0.0, 2.0))
    now = {"value": 0.0}

    monkeypatch.setattr(
        manager,
        "_wait_current_task_result",
        lambda *args, **kwargs: TaskResult.SUCCEEDED)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.time",
        lambda: now["value"])
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep",
        lambda _duration: now.update(value=99.0))

    result = manager._finalize_single_goal_pose(0.0, 0.0, 0.0)

    assert result == TaskResult.FAILED


def test_single_finalize_aligns_yaw_when_close_but_not_strict_xy(monkeypatch):
    manager = make_manager((0.08, 0.0, 2.0))
    manager.server.single_final_accept_distance = 0.10
    manager.server.single_final_yaw_align_distance = 0.12
    manager.server.single_final_align_min_speed = 0.02
    manager.server.single_final_align_max_speed = 0.08
    manager.server.single_final_direct_yaw_gain = 0.14
    now = {"value": 0.0}
    calls = {"align": 0}

    def align_yaw(*_args, **_kwargs):
        calls["align"] += 1
        manager.server.navigator.pose = (0.08, 0.0, 0.02)
        return True

    monkeypatch.setattr(manager, "_direct_align_yaw", align_yaw)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.time",
        lambda: now["value"])
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep",
        lambda duration: now.update(value=now["value"] + max(0.12, float(duration))))

    result = manager._finalize_single_goal_pose(0.0, 0.0, 0.0)

    assert result == TaskResult.SUCCEEDED
    assert calls["align"] == 1
    assert manager.navigator.goals == []


def test_queue_finalize_uses_dynamic_fast_yaw_alignment_for_large_error(monkeypatch):
    manager = make_manager((0.03, 0.0, 2.06))
    manager.server.queue_segment_arrival_tolerance = 0.25
    manager.server.queue_segment_xy_fail_tolerance = 0.80
    manager.server.queue_segment_final_yaw_tolerance = 0.12
    manager.server.queue_segment_final_timeout = 40.0
    manager.server.queue_segment_final_stable_hold = 0.0
    manager.server.queue_final_align_min_speed = 0.035
    manager.server.queue_final_align_max_speed = 0.16
    manager.server.queue_final_direct_yaw_gain = 0.35
    manager.server.queue_final_align_expected_speed = 0.12
    manager.server.queue_final_align_timeout_margin = 5.0
    manager.server.queue_final_align_max_timeout = 24.0
    now = {"value": 0.0}
    calls = []

    def align_yaw(target, tolerance, timeout, min_speed, max_speed, label, gain=0.8):
        calls.append({
            "target": target,
            "tolerance": tolerance,
            "timeout": timeout,
            "min_speed": min_speed,
            "max_speed": max_speed,
            "label": label,
            "gain": gain,
        })
        manager.server.navigator.pose = (0.03, 0.0, 0.02)
        return True

    monkeypatch.setattr(manager, "_direct_align_yaw", align_yaw)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.time",
        lambda: now["value"])
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep",
        lambda duration: now.update(value=now["value"] + float(duration)))

    result = manager._finalize_queue_segment_pose_impl(
        3, 9, 0.0, 0.0, 0.0, tag="tag_4")

    assert result == TaskResult.SUCCEEDED
    assert len(calls) == 1
    assert calls[0]["timeout"] > 17.0
    assert calls[0]["min_speed"] == pytest_approx(0.035)
    assert calls[0]["max_speed"] == pytest_approx(0.16)
    assert calls[0]["gain"] == pytest_approx(0.35)
    assert "tag_4" in calls[0]["label"]


def test_single_self_localization_is_blocked_when_final_yaw_is_outside_tolerance(monkeypatch):
    manager = make_manager((1.0, 2.0, 2.0))

    monkeypatch.setattr(
        manager,
        "_finalize_single_goal_pose",
        lambda *args, **kwargs: TaskResult.SUCCEEDED)

    manager.run_navigation_task(
        "SINGLE",
        {"x": 1.0, "y": 2.0, "theta": 0.0})

    assert manager.server.single_self_localization_calls == []
    assert manager.server.finished[-1] == (TaskResult.FAILED, "SINGLE")


def test_queue_segment_arrival_triggers_post_goal_self_localization():
    manager = make_manager((1.0, 2.0, 0.3))

    result = manager._maybe_anchor_queue_segment_pose(
        1, 2, 1.0, 2.0, 0.3, tag="tag_1", waypoint={"tag": "tag_1"})

    assert result is True
    assert manager.server.queue_self_localization_calls == [{
        "idx": 1,
        "total": 2,
        "x": 1.0,
        "y": 2.0,
        "theta": 0.3,
        "tag": "tag_1",
    }]


def test_queue_tf_recovery_requires_consecutive_healthy_samples(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.queue_tf_recovery_timeout_sec = 5.0
    manager.server.queue_tf_recovery_healthy_samples = 3
    checks = iter([
        (True, ""),
        (False, "TF map->base_link is stale (2.10s)"),
        (True, ""),
        (True, ""),
        (True, ""),
    ])
    untrusted = []
    manager.server._check_pose_health = lambda: next(checks)
    manager.server._mark_pose_untrusted = untrusted.append
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    result = manager._recover_queue_tf_health(
        "queue_segment_1_runtime",
        "TF map->base_link is stale (2.10s)")

    assert result == TaskResult.SUCCEEDED
    assert manager.server.navigator.cancel_count == 1
    assert untrusted == []

    unsettled = make_manager((0.0, 0.0, 0.0))
    unsettled.server.queue_tf_recovery_timeout_sec = 0.5
    unsettled.server.queue_tf_recovery_healthy_samples = 1
    unsettled.server.queue_segment_action_idle_timeout = 0.0
    unsettled.server._check_pose_health = lambda: (True, "")
    unsettled.server._mark_pose_untrusted = lambda _reason: None
    unsettled.server.navigator.isTaskComplete = lambda: False

    result = unsettled._recover_queue_tf_health(
        "queue_segment_1_runtime",
        "TF map->base_link unavailable")

    assert result == TaskResult.FAILED
    assert unsettled.server.navigator.cancel_count == 1
    assert unsettled.server.navigator.goals == []


def test_queue_tf_recovery_timeout_marks_pose_untrusted(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.queue_tf_recovery_timeout_sec = 1.0
    manager.server.queue_tf_recovery_healthy_samples = 3
    untrusted = []
    manager.server._check_pose_health = lambda: (
        False, "TF map->base_link unavailable")
    manager.server._mark_pose_untrusted = untrusted.append
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    result = manager._recover_queue_tf_health(
        "queue_segment_1_runtime",
        "TF map->base_link unavailable")

    assert result == TaskResult.FAILED
    assert len(untrusted) == 1
    assert "TF map->base_link unavailable" in untrusted[0]


def test_queue_tf_retries_do_not_exceed_segment_attempt_budget(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.queue_start_max_goal_distance = 100.0
    manager.server.queue_start_goal_distance_warn_only = True
    manager.server.queue_segment_max_attempts = 2
    manager.server.queue_tf_recovery_timeout_sec = 5.0
    manager.server.queue_tf_recovery_healthy_samples = 3
    manager.server.queue_segment_nav_arrival_verify = False
    manager.server.queue_segment_refine_enabled = False
    manager.server.queue_segment_finalize_enabled = True
    manager.server.queue_continue_on_segment_failure = False
    manager.server._mark_pose_untrusted = lambda _reason: None

    navigator = manager.server.navigator
    navigator.active = False

    def dispatch(*args, **kwargs):
        navigator.goals.append((args, kwargs))
        navigator.active = True
        return True

    def cancel():
        navigator.cancel_count += 1
        navigator.active = False

    navigator.goToPoseByPoint = dispatch
    navigator.cancelTask = cancel
    navigator.isTaskComplete = lambda: not navigator.active

    health_checks = iter(
        [(False, "TF map->base_link is stale (2.10s)")] + [(True, "")] * 3 +
        [(False, "TF map->base_link is stale (2.20s)")] + [(True, "")] * 3)
    manager.server._check_pose_health = lambda: next(health_checks)
    manager.server._snapshot_odom_map_baseline = lambda: None
    monkeypatch.setattr(manager, "_wait_queue_segment_idle", lambda *_args: True)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    result = manager._run_queue_waypoints_sequentially([{
        "x": 1.0,
        "y": 0.0,
        "theta": 0.0,
        "tag": "tag_1",
    }])

    assert result == TaskResult.FAILED
    assert len(navigator.goals) == 2


def test_waypoint_summary_is_finalized_on_cancel_and_exception(monkeypatch):
    waypoint = {"x": 1.0, "y": 0.0, "theta": 0.0, "tag": "tag_1"}

    canceled = make_manager((0.0, 0.0, 0.0))
    canceled._cancel_requested.set()
    canceled.run_navigation_task(
        "WAYPOINTS", {"waypoints": [waypoint], "home_pose": None})
    assert canceled._get_last_queue_summary()["status"] == "canceled"

    failed = make_manager((0.0, 0.0, 0.0))
    monkeypatch.setattr(
        failed,
        "_prepare_queue_waypoints",
        lambda _data: (_ for _ in ()).throw(RuntimeError("queue test failure")))
    failed.run_navigation_task(
        "WAYPOINTS", {"waypoints": [waypoint], "home_pose": None})
    assert failed._get_last_queue_summary()["status"] == "failed"


def test_waypoint_summary_preserves_partial_success(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    waypoint = {"x": 1.0, "y": 0.0, "theta": 0.0, "tag": "tag_1"}

    def run_partial(_waypoints):
        summary = manager._get_last_queue_summary()
        summary["skipped"].append({"index": 1, "label": "tag_1"})
        manager._set_last_queue_summary(summary)
        return TaskResult.SUCCEEDED

    monkeypatch.setattr(manager, "_prepare_queue_waypoints", lambda _data: [waypoint])
    monkeypatch.setattr(manager, "_run_queue_waypoints_sequentially", run_partial)
    monkeypatch.setattr(manager, "_maybe_refine_queue_final_waypoint", lambda _waypoint: None)

    manager.run_navigation_task(
        "WAYPOINTS", {"waypoints": [waypoint], "home_pose": None})

    summary = manager._get_last_queue_summary()
    assert summary["status"] == "partial_succeeded"
    assert summary["skipped"] == [{"index": 1, "label": "tag_1"}]


def test_queue_skips_unreachable_patrol_point_when_continuation_is_enabled():
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.queue_continue_on_segment_failure = True
    manager.server.queue_max_consecutive_failures = 2
    summary = {'completed': [], 'failed': [], 'skipped': [], 'total': 2}

    continued = manager._queue_skip_or_fail_segment(
        1, 2, {'tag': 'tag_4'}, TaskResult.FAILED, summary, 1,
        'Target remains blocked with healthy navigation data.')

    assert continued is True
    assert summary['failed'][0]['tag'] == 'tag_4'
    assert summary['skipped'][0]['tag'] == 'tag_4'


def test_queue_stuck_recovery_is_no_motion_and_preserves_global_obstacles(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.queue_stuck_timeout = 8.0
    manager.server.queue_stuck_max_recoveries = 2
    manager.server.queue_stuck_spin_timeout = 12.0
    manager.server.queue_stuck_backup_enabled = True
    manager.server.queue_stuck_backup_distance = 0.20
    manager.server.queue_stuck_backup_speed = 0.035
    manager.server.queue_stuck_backup_timeout = 10.0
    manager.server.queue_segment_retry_delay = 0.0
    calls = []

    manager.server.navigator.clearAllCostmaps = lambda: calls.append("clear_global")
    manager.server.navigator.clearLocalCostmap = lambda: calls.append("clear_local")
    manager.server.navigator.spin = (
        lambda **kwargs: calls.append(("spin", kwargs)) or True)
    manager.server.navigator.backup = (
        lambda **kwargs: calls.append(("backup", kwargs)) or True)
    monkeypatch.setattr(manager, "_run_queue_direct_backup", (
        lambda distance, speed, label: calls.append(
            ("direct_backup", distance, speed, label)) or True))
    monkeypatch.setattr(manager, "_wait_for_new_queue_scan", lambda *_args: True)
    monkeypatch.setattr(
        manager,
        "_wait_current_task_result",
        lambda _context, **_kwargs: TaskResult.FAILED)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    assert manager._run_queue_stuck_recovery(9, 17, 1, 1) == (True, False)
    assert not any(
        isinstance(call, tuple) and call[0] in {"backup", "direct_backup", "spin"}
        for call in calls)
    assert "clear_local" in calls
    assert "clear_global" not in calls


def test_failed_stuck_backup_stops_queue_without_dispatching_next_waypoint(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    manager.server.queue_start_max_goal_distance = 100.0
    manager.server.queue_start_goal_distance_warn_only = True
    manager.server.queue_segment_max_attempts = 1
    manager.server.queue_stuck_timeout = 8.0
    manager.server.queue_stuck_min_move = 0.025
    manager.server.queue_stuck_min_yaw = 0.05
    manager.server.queue_stuck_max_recoveries = 1
    manager.server.queue_stuck_spin_timeout = 12.0
    manager.server.queue_stuck_backup_enabled = True
    manager.server.queue_stuck_backup_distance = 0.20
    manager.server.queue_stuck_backup_speed = 0.035
    manager.server.queue_stuck_backup_timeout = 10.0
    manager.server.queue_stuck_direct_backup_enabled = False
    manager.server.queue_segment_retry_delay = 0.0
    manager.server.queue_doorway_centering_max_attempts = 0
    manager.server.queue_continue_on_segment_failure = True
    manager.server.queue_max_consecutive_failures = 10
    navigator = manager.server.navigator
    navigator.active = False
    backup_calls = []

    def dispatch(*args, **kwargs):
        navigator.goals.append((args, kwargs))
        navigator.active = True
        return True

    def cancel():
        navigator.cancel_count += 1
        navigator.active = False

    navigator.goToPoseByPoint = dispatch
    navigator.cancelTask = cancel
    navigator.isTaskComplete = lambda: not navigator.active
    navigator.clearAllCostmaps = lambda: None
    navigator.clearLocalCostmap = lambda: None
    manager.server.queue_obstacle_state_machine_enabled = False
    navigator.spin = lambda **_kwargs: True
    navigator.backup = (
        lambda **kwargs: backup_calls.append(kwargs) or True)
    monkeypatch.setattr(manager, "_wait_queue_segment_idle", lambda *_args: True)
    monkeypatch.setattr(
        manager, "_snapshot_odom_map_baseline", lambda: None, raising=False)
    monkeypatch.setattr(
        manager, "_check_pose_health", lambda: (True, ""), raising=False)
    monkeypatch.setattr(
        manager, "_maybe_correct_map_pose_from_wheel_odom", lambda *_args: True,
        raising=False)
    monkeypatch.setattr(manager, "_is_queue_segment_stuck", lambda *_args: True)
    monkeypatch.setattr(manager, "_log_queue_doorway_diagnostic", lambda *_args, **_kwargs: None)
    monkeypatch.setattr(
        manager, "_queue_recovery_spin_delta", lambda _count: (0.18, "test"))
    monkeypatch.setattr(
        manager, "_wait_current_task_result", lambda *_args, **_kwargs: TaskResult.FAILED)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    result = manager._run_queue_waypoints_sequentially([
        {"x": 1.0, "y": 0.0, "theta": 0.0, "tag": "tag_9"},
        {"x": 2.0, "y": 0.0, "theta": 0.0, "tag": "tag_10"},
    ])

    summary = manager._get_last_queue_summary()
    assert result == TaskResult.FAILED
    # One no-motion redispatch is allowed; there must be no blind backup/spin.
    assert len(navigator.goals) == 2
    assert backup_calls == []
    assert summary["skipped"] == []
    assert summary["failed"][0]["reason"] == "blocked_obstacle"


def pytest_approx(value):
    import pytest

    return pytest.approx(value, abs=1e-3)


def test_dynamic_obstacle_state_machine_probes_left_then_right(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.25))
    manager.server.queue_obstacle_state_machine_enabled = True
    manager.server.queue_obstacle_dynamic_wait_sec = 2.5
    manager.server.queue_obstacle_probe_yaw = math.pi / 2.0
    manager.server.queue_obstacle_probe_settle_sec = 0.0
    calls = []

    monkeypatch.setattr(manager, '_cancel_queue_nav_and_wait', lambda *_a, **_k: True)
    monkeypatch.setattr(manager, '_stop_direct_cmd', lambda: None)
    monkeypatch.setattr(manager, '_wait_dynamic_obstacle_clear', lambda *_a, **_k: False)

    def probe(_idx, _total, label, probe_yaw, *_goal):
        calls.append((label, probe_yaw))
        return label == 'right'

    monkeypatch.setattr(manager, '_probe_queue_bypass_side', probe)

    assert manager._run_queue_obstacle_state_machine(1, 3, 2.0, 1.0, 0.0) is True
    assert [item[0] for item in calls] == ['left', 'right']
    assert calls[0][1] == pytest_approx(0.25 + math.pi / 2.0)
    assert calls[1][1] == pytest_approx(0.25 - math.pi / 2.0)


def recovery_clock(monkeypatch):
    now = {'value': 100.0}
    module = sys.modules[NavigationTaskManager.__module__]
    monkeypatch.setattr(module.time, 'time', lambda: now['value'])
    monkeypatch.setattr(module.time, 'monotonic', lambda: now['value'])
    monkeypatch.setattr(module.time, 'sleep',
                        lambda seconds: now.update(value=now['value'] + seconds))
    return now


def test_precision_correction_does_not_repeat_zero_motion_success(monkeypatch):
    manager = make_manager((0.156, 0.0, 0.062))
    recovery_clock(monkeypatch)
    assert manager._finalize_single_goal_pose(0.0, 0.0, 0.0) == TaskResult.FAILED
    assert len(manager.navigator.goals) == 2
    assert all(kwargs['behavior_tree'] == 'nav_precision.xml'
               for _, kwargs in manager.navigator.goals)
    assert manager._navigation_failure[0] == 'FINALIZE_NO_PROGRESS'


def test_precision_correction_can_converge_then_align_heading(monkeypatch):
    manager = make_manager((0.156, 0.0, 0.2))
    recovery_clock(monkeypatch)

    def goal(*args, **kwargs):
        assert kwargs['behavior_tree'] == 'nav_precision.xml'
        manager.navigator.pose = (0.04, 0.0, 0.2)
        return True

    def align(*args, **kwargs):
        manager.navigator.pose = (0.04, 0.0, 0.02)
        return True

    manager.navigator.goToPoseByPoint = goal
    monkeypatch.setattr(manager, '_direct_align_yaw', align)
    assert manager._finalize_single_goal_pose(0.0, 0.0, 0.0) == TaskResult.SUCCEEDED


def test_queue_precision_correction_has_same_no_progress_guard(monkeypatch):
    manager = make_manager((0.156, 0.0, 0.062))
    manager.server.queue_segment_final_timeout = 20.0
    recovery_clock(monkeypatch)
    assert manager._finalize_queue_segment_pose_impl(1, 1, 0, 0, 0) == TaskResult.FAILED
    assert len(manager.navigator.goals) == 2
    assert manager._navigation_failure[0] == 'FINALIZE_NO_PROGRESS'


def test_navigation_request_replay_survives_ack_new_task_and_restart(tmp_path):
    manager = make_manager((0, 0, 0))
    manager._task_result_path = str(tmp_path / 'navigation_task_result.json')
    payload = {'attempt_id': 'one', 'task_id': 'task', 'pose': {'x': 1, 'y': 0}}
    context = {**payload, 'request_pose': payload['pose'], 'task_kind': 'NAVIGATION'}
    assert manager._claim_task(context)
    assert not manager._claim_task(context)
    assert manager.request_replay(payload, 'NAVIGATION')[0]['duplicate']
    manager._finish_task_result(TaskResult.SUCCEEDED, 'SINGLE', context)
    manager.acknowledge_task_result('one')
    manager.active.clear()
    assert manager._claim_task({'attempt_id': 'two', 'task_kind': 'NAVIGATION'})
    assert manager.get_task_result('one')['status'] == 'SUCCEEDED'
    restored = NavigationTaskManager(
        types.SimpleNamespace(state_dir_path=tmp_path), RobotState, TaskResult)
    assert restored.request_replay(payload, 'NAVIGATION')[0]['task_result']['status'] == 'SUCCEEDED'
    assert restored.get_task_result('two')['status'] == 'INTERRUPTED'
    assert restored.request_replay({**payload, 'pose': {'x': 2, 'y': 0}}, 'NAVIGATION')[1] == 409
    assert not restored._claim_task(context)


def prepare_recovery(manager, monkeypatch):
    events = []
    recovery_clock(monkeypatch)
    monkeypatch.setattr(manager, '_recovery_health', lambda **kw: (True, ''))
    monkeypatch.setattr(manager, '_cancel_queue_nav_and_wait', lambda *a, **k: manager.navigator.cancelTask() or True)
    monkeypatch.setattr(manager, '_wait_for_new_queue_scan', lambda *a, **k: True)
    manager.navigator.clearAllCostmaps = lambda: events.append('clear')
    manager.navigator.spin = lambda **kw: events.append(('spin', kw['spin_dist'])) or True
    monkeypatch.setattr(manager, '_wait_current_task_result', lambda *a, **k: TaskResult.SUCCEEDED)
    return events


def test_recovery_levels_finish_in_degraded_wait_with_no_path(monkeypatch):
    manager = make_manager((0, 0, 0))
    events = prepare_recovery(manager, monkeypatch)
    monkeypatch.setattr(manager, '_wait_navigation_attempt',
                        lambda _: (TaskResult.FAILED, 'nav2_result'))
    monkeypatch.setattr(manager, '_queue_target_has_path', lambda *a: False)
    assert manager._wait_navigation_with_recovery(2, 0, 0) == TaskResult.FAILED
    assert events == ['clear'] * 4
    assert manager.navigator.goals == []
    assert manager.recovery_snapshot()['state'] == 'waiting_revisit'
    assert manager._navigation_failure[0] == 'GOAL_UNREACHABLE'


def test_recovery_replans_without_clear_when_path_exists(monkeypatch):
    manager = make_manager((0, 0, 0))
    events = prepare_recovery(manager, monkeypatch)
    results = iter([(TaskResult.FAILED, 'nav2_result'), (TaskResult.SUCCEEDED, 'nav2_result')])
    monkeypatch.setattr(manager, '_wait_navigation_attempt', lambda _: next(results))
    monkeypatch.setattr(manager, '_queue_target_has_path', lambda *a: True)
    assert manager._wait_navigation_with_recovery(2, 0, 0) == TaskResult.SUCCEEDED
    assert events == []
    assert len(manager.navigator.goals) == 1


@pytest.mark.parametrize('cause', ['health_failed', 'health_recovered'])
def test_localization_failure_does_not_trigger_motion_escape(monkeypatch, cause):
    manager = make_manager((0, 0, 0))
    events = prepare_recovery(manager, monkeypatch)
    results = iter([(TaskResult.FAILED, cause), (TaskResult.SUCCEEDED, 'nav2_result')])
    monkeypatch.setattr(manager, '_wait_navigation_attempt', lambda _: next(results))
    monkeypatch.setattr(manager, '_queue_target_has_path', lambda *a: True)
    result = manager._wait_navigation_with_recovery(2, 0, 0)
    assert result == TaskResult.SUCCEEDED
    assert events == []


def test_cancel_during_clear_prevents_spin_backtrack_and_goal(monkeypatch):
    manager = make_manager((0, 0, 0))
    events = prepare_recovery(manager, monkeypatch)
    monkeypatch.setattr(manager, '_wait_navigation_attempt',
                        lambda _: (TaskResult.FAILED, 'nav2_result'))
    monkeypatch.setattr(manager, '_queue_target_has_path', lambda *a: False)
    manager.navigator.clearAllCostmaps = lambda: manager._cancel_requested.set()
    assert manager._wait_navigation_with_recovery(2, 0, 0) == TaskResult.CANCELED
    assert manager.navigator.goals == [] and events == []


def test_action_cancel_timeout_is_not_treated_as_idle(monkeypatch):
    manager = make_manager((0, 0, 0))
    recovery_clock(monkeypatch)
    manager.navigator.isTaskComplete = lambda: False
    assert not manager._cancel_queue_nav_and_wait('test', timeout_sec=0.5)



def test_backtrack_rejects_unknown_rear_rays_even_if_front_is_valid(monkeypatch):
    manager = make_manager((0, 0, 0))
    recovery_clock(monkeypatch)
    scan = make_full_scan()
    scan.ranges = [float('inf') if math.cos(scan.angle_min + i * scan.angle_increment) < -0.25 else r
                   for i, r in enumerate(scan.ranges)]
    manager.server._last_scan = scan
    manager.server._last_scan_monotonic = 99.9
    manager.server._scan_generation = 1
    assert manager._queue_escape_backup_safety(0.2, require_rear_coverage=True)[1] == 'rear_scan_unknown'


def test_backup_health_loss_stops_before_reverse_command(monkeypatch):
    manager = make_manager((0, 0, 0))
    recovery_clock(monkeypatch)
    manager._get_latest_odom_pose = lambda **kw: (0, 0, 0)
    monkeypatch.setattr(manager, '_wait_queue_escape_backup_precheck', lambda _: True)
    assert not manager._run_queue_direct_backup(0.2, 0.035, 'test', trajectory_guard=lambda: False)
    assert all(msg.linear.x == 0 for msg in manager.cmd_vel_pub.messages)


def test_scoped_cancel_does_not_cancel_a_different_active_task():
    manager = make_manager((0, 0, 0))
    assert manager._claim_task({'attempt_id': 'active'})
    manager.cancel_attempt('delayed')
    assert manager.navigator.cancel_count == 0
    assert manager.get_task_result('delayed')['status'] == 'CANCELED'
    assert not manager._claim_task({'attempt_id': 'delayed'})
    manager.cancel_attempt('active')
    assert manager._cancel_requested.is_set()


@pytest.mark.parametrize('fault', ['none', 'scan_stale', 'scan_message_stale', 'scan_sparse', 'odom_stale', 'localization'])
def test_motion_recovery_health_requires_all_sources(monkeypatch, fault):
    manager = make_manager((0, 0, 0))
    recovery_clock(monkeypatch)
    manager.server._last_scan = make_full_scan()
    manager.server._last_scan_monotonic = 99.9
    manager.server._depth_obstacle_error = lambda: None
    manager._get_latest_odom_pose = lambda **kw: (0, 0, 0)
    if fault == 'scan_stale':
        manager.server._last_scan_monotonic = 98
    elif fault == 'scan_message_stale':
        manager.server._last_scan.header.stamp.sec = 90
    elif fault == 'scan_sparse':
        manager.server._last_scan.ranges = [float('inf')] * 720
    elif fault == 'odom_stale':
        manager._get_latest_odom_pose = lambda **kw: None
    elif fault == 'localization':
        manager.server._check_navigation_pose_health = lambda **kw: (False, 'AMCL stale')
    assert manager._recovery_health()[0] == (fault == 'none')


def test_runtime_health_recovers_while_stopped_before_goal_retry(monkeypatch):
    manager = make_manager((0, 0, 0))
    events = prepare_recovery(manager, monkeypatch)
    checks = iter([(False, 'AMCL stale'), (True, ''), (True, '')])
    monkeypatch.setattr(manager, '_recovery_health', lambda **kw: next(checks, (True, '')))
    manager.navigator.isTaskComplete = lambda: bool(manager.navigator.goals)
    monkeypatch.setattr(manager, '_queue_target_has_path', lambda *a: True)
    assert manager._wait_navigation_with_recovery(2, 0, 0) == TaskResult.SUCCEEDED
    assert events == []
    assert len(manager.navigator.goals) == 1
    assert manager.navigator.cancel_count >= 1
    assert all(msg.linear.x == 0 and msg.angular.z == 0 for msg in manager.cmd_vel_pub.messages)


def test_live_stall_enters_clear_replan_and_can_finish(monkeypatch):
    manager = make_manager((0, 0, 0))
    recovery_clock(monkeypatch)
    monkeypatch.setattr(manager, '_recovery_health', lambda **kw: (True, ''))
    monkeypatch.setattr(manager, '_wait_for_new_queue_scan', lambda *a, **kw: True)
    monkeypatch.setattr(manager, '_queue_target_has_path', lambda *a: True)
    done = {'value': False}
    manager.navigator.isTaskComplete = lambda: done['value']
    manager.navigator.clearAllCostmaps = lambda: None
    manager.navigator.cancelTask = lambda: done.update(value=True)

    def navigate(*args, **kwargs):
        manager.navigator.pose = (2, 0, 0)
        return True

    manager.navigator.goToPoseByPoint = navigate
    assert manager._wait_navigation_with_recovery(2, 0, 0) == TaskResult.SUCCEEDED
    assert manager.recovery_snapshot()['level'] == 1


def test_failure_snapshot_is_saved_with_specific_reason(tmp_path):
    manager = make_manager((0, 0, 0))
    manager._task_result_path = str(tmp_path / 'result.json')
    manager._claim_task({'attempt_id': 'one'})
    manager._set_navigation_failure('RECOVERY_EXHAUSTED', 'Waiting for dispatch')
    manager._finish_task_result(TaskResult.FAILED, 'SINGLE')
    result = manager.get_task_result()
    assert result['reason_code'] == 'RECOVERY_EXHAUSTED'
    assert 'scan_age_sec' in result['diagnostics']
    assert 'load_average' in result['diagnostics']


@pytest.mark.parametrize('route,kind', [('_handle_navigate_to_pose', 'NAVIGATION'),
                                       ('_handle_go_home', 'RETURN_HOME')])
def test_http_repeated_request_returns_result_while_robot_busy(route, kind):
    from flask import Flask, request, jsonify

    manager = make_manager((0, 0, 0))
    payload = {'attempt_id': 'one', 'task_id': 'task', 'pose': {'x': 2, 'y': 0}}
    assert manager._claim_task({**payload, 'task_kind': kind, 'request_pose': payload['pose']})
    handler = load_http_server_method(route, request=request, jsonify=jsonify)
    server = types.SimpleNamespace(task_manager=manager, _navigation_request_allowed=lambda: False)
    app = Flask(__name__)
    with app.test_request_context('/navigate', method='POST', json=payload):
        response, status = handler(server)
        assert status == 200 and response.json['duplicate']
    with app.test_request_context('/navigate', method='POST', json={**payload, 'pose': {'x': 3, 'y': 0}}):
        response, status = handler(server)
        assert status == 409 and response.json['error_code'] == 'ATTEMPT_CONFLICT'


def test_single_runtime_uses_shared_recovery(monkeypatch):
    manager = make_manager((1, 2, 0))
    manager.server.layered_recovery_enabled = True
    manager.server.post_goal_refine_enabled = False
    calls = []
    monkeypatch.setattr(manager, '_wait_navigation_with_recovery',
                        lambda *a: calls.append(a) or TaskResult.FAILED)
    manager.run_navigation_task('SINGLE', {'x': 1, 'y': 2, 'theta': 0})
    assert calls == [(1, 2, 0)]
    assert len(manager.navigator.goals) == 1


def test_queue_runtime_uses_shared_recovery_and_stops_after_exhaustion(monkeypatch):
    manager = make_manager((0, 0, 0))
    manager.server.layered_recovery_enabled = True
    manager.server.queue_start_max_goal_distance = 100
    manager.server.queue_segment_max_attempts = 10
    manager.server.queue_continue_on_segment_failure = False
    manager.server._snapshot_odom_map_baseline = lambda: None
    monkeypatch.setattr(manager, '_wait_queue_segment_idle', lambda *a: True)
    calls = []
    monkeypatch.setattr(manager, '_wait_navigation_with_recovery',
                        lambda *a: calls.append(a) or TaskResult.FAILED)
    assert manager._run_queue_waypoints_sequentially([
        {'x': 1, 'y': 0, 'theta': 0}, {'x': 2, 'y': 0, 'theta': 0}]) == TaskResult.FAILED
    assert calls == [(1, 0, 0)]
    assert len(manager.navigator.goals) == 1


def test_planner_timeout_does_not_trigger_motion_recovery(monkeypatch):
    manager = make_manager((0, 0, 0))
    events = prepare_recovery(manager, monkeypatch)
    monkeypatch.setattr(manager, '_wait_navigation_attempt',
                        lambda _: (TaskResult.FAILED, 'nav2_result'))

    def unavailable(*args):
        raise TimeoutError('ComputePathToPose server unavailable')

    monkeypatch.setattr(manager, '_queue_target_has_path', unavailable)
    assert manager._wait_navigation_with_recovery(2, 0, 0) == TaskResult.FAILED
    assert events == []
    assert manager._navigation_failure[0] == 'PLANNER_TIMEOUT'


def test_finalize_exception_is_not_accepted_as_success(monkeypatch):
    manager = make_manager((1, 2, 0))

    def failed(*args, **kwargs):
        raise RuntimeError('precision tree unavailable')

    monkeypatch.setattr(manager, '_finalize_single_goal_pose', failed)
    manager.run_navigation_task('SINGLE', {'x': 1, 'y': 2, 'theta': 0})
    assert manager.server.finished[-1][0] == TaskResult.FAILED
    assert manager.get_task_result()['reason_code'] == 'FINALIZE_ERROR'


def test_finalize_rejects_unhealthy_localization_even_at_goal(monkeypatch):
    manager = make_manager((0, 0, 0))
    recovery_clock(monkeypatch)
    manager.server._check_navigation_pose_health = lambda **kw: (False, 'TF stale')
    monkeypatch.setattr(manager, '_wait_direct_alignment_pose_health', lambda *a, **kw: False)
    assert manager._finalize_single_goal_pose(0, 0, 0) == TaskResult.FAILED
    assert manager._navigation_failure[0] == 'FINALIZE_LOCALIZATION_UNAVAILABLE'
    assert manager.navigator.goals == []


def test_late_action_response_cancels_only_its_own_goal():
    path = HTTP_SERVER_PATH.with_name('robot_navigator.py')
    tree = ast.parse(path.read_text(encoding='utf-8'))
    function = next(n for cls in tree.body if isinstance(cls, ast.ClassDef)
                    for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == '_cancel_late_goal')
    scope = {}
    exec(compile(ast.Module(body=[function], type_ignores=[]), str(path), 'exec'), scope)
    canceled, errors = [], []
    server = types.SimpleNamespace(
        _pending_goal_lock=threading.Lock(), _pending_goal_responses=[],
        goal_handle=types.SimpleNamespace(cancel_goal_async=lambda: canceled.append('new')),
        error=lambda message: errors.append(message))
    old = types.SimpleNamespace(accepted=True, cancel_goal_async=lambda: canceled.append('old'))
    scope['_cancel_late_goal'](server, types.SimpleNamespace(result=lambda: old))
    assert canceled == ['old']

    def failed():
        raise RuntimeError('transport gone')

    scope['_cancel_late_goal'](server, types.SimpleNamespace(result=failed))
    assert errors and canceled == ['old']


def test_continuous_navigation_progress_is_not_cut_off_by_recovery_budget(monkeypatch):
    manager = make_manager((0, 0, 0))
    now = recovery_clock(monkeypatch)
    monkeypatch.setattr(manager, '_recovery_health', lambda **kw: (True, ''))
    manager.navigator.getCurrentPose = lambda: ((now['value'] - 100) * 0.2, 0, 0)
    manager.navigator.isTaskComplete = lambda: now['value'] >= 165
    result, cause = manager._wait_navigation_attempt(None)
    assert result == TaskResult.SUCCEEDED and cause == 'nav2_result'
    assert now['value'] >= 165 and manager.navigator.cancel_count == 0


def test_cancel_during_http_precheck_blocks_late_goal_start():
    from flask import Flask, request, jsonify

    manager = make_manager((0, 0, 0))
    payload = {'attempt_id': 'late', 'task_id': 'task', 'pose': {'x': 2, 'y': 0}}
    started = []

    def precheck(_context):
        manager.cancel_attempt('late')
        return None

    def start(_pose, context):
        accepted = manager._claim_task(context)
        if accepted:
            started.append(context)
        return accepted

    manager.start_single = start
    handler = load_http_server_method('_handle_navigate_to_pose', request=request, jsonify=jsonify)
    server = types.SimpleNamespace(
        task_manager=manager, _navigation_request_allowed=lambda: True,
        _depth_required_navigation_error=lambda: None,
        _localization_required_navigation_error=precheck)
    app = Flask(__name__)
    with app.test_request_context('/navigate', method='POST', json=payload):
        response, status = handler(server)
        assert status == 409
    assert started == []
    assert manager.get_task_result('late')['status'] == 'CANCELED'


def test_normal_navigation_does_not_require_backup_scan_coverage(monkeypatch):
    manager = make_manager((0, 0, 0))
    recovery_clock(monkeypatch)
    scan = make_full_scan()
    scan.angle_increment = math.pi / (len(scan.ranges) - 1)
    manager.server._last_scan = scan
    manager.server._last_scan_monotonic = 99.9
    manager.server._depth_obstacle_error = lambda: None
    manager._get_latest_odom_pose = lambda **kw: (0, 0, 0)
    assert manager._recovery_health()[0]
    assert not manager._recovery_health(motion=True)[0]


def test_monitor_distinguishes_recent_callback_from_old_sensor_message(monkeypatch):
    manager = make_manager((0, 0, 0))
    recovery_clock(monkeypatch)
    manager.server._last_scan_monotonic = 99.9
    manager.server._last_scan = types.SimpleNamespace(
        header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=95, nanosec=0)))
    snapshot = manager.health_snapshot()
    assert snapshot['scan_age_sec'] == 0.1
    assert snapshot['scan_message_age_sec'] == 5.0


def test_transient_planner_timeout_retries_without_motion_recovery(monkeypatch):
    manager = make_manager((0, 0, 0))
    events = prepare_recovery(manager, monkeypatch)
    results = iter([(TaskResult.FAILED, 'nav2_result'), (TaskResult.SUCCEEDED, 'nav2_result')])
    monkeypatch.setattr(manager, '_wait_navigation_attempt', lambda _: next(results))
    calls = []

    def plan(*_args):
        calls.append(True)
        if len(calls) == 1:
            raise TimeoutError('ComputePathToPose result timed out')
        return True

    monkeypatch.setattr(manager, '_queue_target_has_path', plan)
    assert manager._wait_navigation_with_recovery(2, 0, 0) == TaskResult.SUCCEEDED
    assert len(calls) == 3
    assert events == []
    assert len(manager.navigator.goals) == 1


def test_planner_retry_stops_when_old_action_does_not_stop(monkeypatch):
    manager = make_manager((0, 0, 0))
    prepare_recovery(manager, monkeypatch)
    calls = []

    def plan(*_args):
        calls.append(True)
        raise TimeoutError('ComputePathToPose result timed out')

    monkeypatch.setattr(manager, '_queue_target_has_path', plan)
    monkeypatch.setattr(manager, '_cancel_queue_nav_and_wait', lambda *a, **k: False)
    with pytest.raises(TimeoutError, match='did not stop'):
        manager._recovery_target_has_path(2, 0, 0, 200.0)
    assert len(calls) == 1
    assert not manager.navigator.goals


def test_planner_retry_obeys_cancel_and_total_budget(monkeypatch):
    manager = make_manager((0, 0, 0))
    prepare_recovery(manager, monkeypatch)
    calls = []

    def plan(*_args):
        calls.append(True)
        manager._cancel_requested.set()
        raise TimeoutError('ComputePathToPose result timed out')

    monkeypatch.setattr(manager, '_queue_target_has_path', plan)
    assert not manager._recovery_target_has_path(2, 0, 0, 200.0)
    assert len(calls) == 1
    manager._cancel_requested.clear()
    calls.clear()
    with pytest.raises(TimeoutError, match='budget exhausted'):
        manager._recovery_target_has_path(2, 0, 0, 102.0)
    assert not calls


def test_replanning_waits_for_healthy_data(monkeypatch):
    manager = make_manager((0, 0, 0))
    prepare_recovery(manager, monkeypatch)
    checks = iter([(False, 'TF stale'), (True, ''), (True, ''), (True, '')])
    monkeypatch.setattr(manager, '_recovery_health', lambda: next(checks))
    calls = []
    monkeypatch.setattr(manager, '_queue_target_has_path', lambda *a: calls.append(True) or True)
    assert manager._recovery_target_has_path(2, 0, 0, 200.0)
    assert calls == [True]


@pytest.mark.parametrize('succeed', [True, False])
def test_legacy_dock_search_has_one_attempt_per_return_home(monkeypatch, succeed):
    manager = make_manager((0, 0, 0))
    recovery_clock(monkeypatch)
    events = []
    statuses = iter(('SEARCH_ARUCO', 'CHARGING') if succeed else ('SEARCH_ARUCO', 'FAILED'))
    manager.server.docking_client = types.SimpleNamespace(
        start_docking=lambda: events.append('start') or True,
        cancel_docking=lambda: events.append('cancel') or True,
        get_status=lambda: next(statuses))
    manager.server.charge_signal_active = True
    monkeypatch.setattr(manager, '_prepare_home_docking_pose', lambda pose: events.append('prepare') or TaskResult.SUCCEEDED)
    assert manager._complete_go_home_docking({}) == (TaskResult.SUCCEEDED if succeed else TaskResult.FAILED)
    assert events == (['prepare', 'start'] if succeed else ['prepare', 'start', 'cancel'])
    assert not manager.server.docking_bypass



def test_legacy_docking_budget_starts_after_approach(monkeypatch):
    manager = make_manager((0, 0, 0))
    now = recovery_clock(monkeypatch)
    manager.server.home_dock_final_timeout = 1.0
    statuses = iter(('SEARCH_ARUCO', 'CHARGING'))
    def prepare(pose):
        now['value'] += 200.0
        return TaskResult.SUCCEEDED
    manager.server.docking_client = types.SimpleNamespace(start_docking=lambda: True, get_status=lambda: next(statuses))
    manager.server.charge_signal_active = True
    monkeypatch.setattr(manager, '_prepare_home_docking_pose', prepare)
    assert manager._complete_go_home_docking({}) == TaskResult.SUCCEEDED















@pytest.mark.parametrize('fault', ['none', 'busy', 'action', 'command', 'nav2', 'health', 'moving', 'nan', 'emergency', 'docking'])
def test_continuation_requires_stopped_previous_action_and_healthy_feedback(monkeypatch, fault):
    manager = make_manager((0, 0, 0))
    manager.server.state = RobotState.IDLE
    manager.server._get_motion_snapshot = lambda: {
        'motion_action_active': fault == 'action', 'cmd_vel_active': fault == 'command'}
    manager.server._latest_odom = types.SimpleNamespace(twist=types.SimpleNamespace(twist=types.SimpleNamespace(
        linear=types.SimpleNamespace(x=0.1 if fault == 'moving' else float('nan') if fault == 'nan' else 0, y=0),
        angular=types.SimpleNamespace(z=0))))
    manager.navigator.isTaskComplete = lambda: fault != 'nav2'
    monkeypatch.setattr(manager, '_recovery_health', lambda: (fault != 'health', 'TF stale'))
    if fault == 'docking':
        manager.server.docking_client = types.SimpleNamespace(can_yield_motion=lambda: False)
    if fault == 'busy':
        manager.active.set()
    if fault == 'emergency':
        manager._task_result = {'reason_code': 'EMERGENCY_STOP'}
    assert manager.continuation_snapshot()['ready'] is (fault == 'none')


def test_recovery_with_front_only_scan_never_spins_or_reverses(monkeypatch):
    manager = make_manager((0, 0, 0))
    events = prepare_recovery(manager, monkeypatch)
    results = iter([(TaskResult.FAILED, 'nav2_result')] * 3 + [(TaskResult.SUCCEEDED, 'nav2_result')])
    monkeypatch.setattr(manager, '_wait_navigation_attempt', lambda _: next(results))
    monkeypatch.setattr(manager, '_queue_target_has_path', lambda *a: True)
    assert manager._wait_navigation_with_recovery(2, 0, 0) == TaskResult.SUCCEEDED
    assert events == []



def test_costmap_timeout_retries_without_motion_recovery(monkeypatch):
    manager = make_manager((0, 0, 0))
    prepare_recovery(manager, monkeypatch)
    results = iter([(TaskResult.FAILED, 'nav2_result'), (TaskResult.SUCCEEDED, 'nav2_result')])
    monkeypatch.setattr(manager, '_wait_navigation_attempt', lambda _: next(results))
    plans = iter([False, True])
    monkeypatch.setattr(manager, '_queue_target_has_path', lambda *a: next(plans))
    clears = []

    def clear():
        clears.append(True)
        if len(clears) == 1:
            raise TimeoutError('clear local costmap delayed')

    manager.navigator.clearAllCostmaps = clear
    assert manager._wait_navigation_with_recovery(2, 0, 0) == TaskResult.SUCCEEDED
    assert len(clears) == 2


def test_costmap_timeout_exhaustion_keeps_specific_failure(monkeypatch):
    manager = make_manager((0, 0, 0))
    prepare_recovery(manager, monkeypatch)
    monkeypatch.setattr(manager, '_wait_navigation_attempt', lambda _: (TaskResult.FAILED, 'nav2_result'))
    monkeypatch.setattr(manager, '_queue_target_has_path', lambda *a: False)
    clears = []

    def clear():
        clears.append(True)
        raise TimeoutError('clear costmap delayed')

    manager.navigator.clearAllCostmaps = clear
    assert manager._wait_navigation_with_recovery(2, 0, 0) == TaskResult.FAILED
    assert len(clears) == 3
    assert manager._navigation_failure[0] == 'COSTMAP_REFRESH_TIMEOUT'
    assert not manager.navigator.goals


@pytest.mark.parametrize('state,age,expected', [('IDLE', 0.1, True), ('FAILED', 0.1, True),
    ('CHARGING', 0.1, True), ('SEARCH_ARUCO', 0.1, False), ('IDLE', 2.0, False), (None, 0.1, False)])
def test_docking_handoff_requires_fresh_terminal_state(state, age, expected):
    tree = ast.parse(HTTP_SERVER_PATH.read_text(encoding='utf-8'))
    cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == 'DockingClient')
    method = next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == 'can_yield_motion')
    scope = {'time': types.SimpleNamespace(monotonic=lambda: 100)}
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(HTTP_SERVER_PATH), 'exec'), scope)
    client = types.SimpleNamespace(last_status=state, _last_status_time=100 - age, _lock=threading.Lock())
    assert scope['can_yield_motion'](client) is expected


def prepare_clockwise_scan(manager, monkeypatch, turn_fraction=1.0):
    events = prepare_recovery(manager, monkeypatch)
    manager.server._last_scan = make_full_scan()
    manager._get_latest_odom_pose = lambda **kw: manager.navigator.pose

    def spin(**kwargs):
        events.append(('spin', kwargs['spin_dist']))
        x, y, yaw = manager.navigator.pose
        manager.navigator.pose = (x, y, manager._normalize_angle(yaw + kwargs['spin_dist'] * turn_fraction))
        return True

    manager.navigator.spin = spin
    return events


def test_clockwise_probe_completes_full_turn_across_yaw_wrap(monkeypatch):
    manager = make_manager((0, 0, -3.0))
    events = prepare_clockwise_scan(manager, monkeypatch)
    scans = []
    monkeypatch.setattr(manager, '_wait_for_new_queue_scan', lambda *a, **kw: scans.append(True) or True)
    assert manager._clockwise_recovery_scan(280) == TaskResult.SUCCEEDED
    turns = [value for kind, value in events if kind == 'spin']
    assert turns == [-math.pi / 2] * 4
    assert sum(turns) == pytest.approx(-2 * math.pi)
    assert len(scans) == 4
    assert manager.recovery_snapshot()['state'] == 'spin_completed'
    assert not manager.server.docking_bypass
    assert not manager.navigator.goals


def test_recovery_prioritizes_full_clockwise_probe_and_preserves_observations(monkeypatch):
    manager = make_manager((0, 0, 0))
    events = prepare_clockwise_scan(manager, monkeypatch)
    results = iter([(TaskResult.FAILED, 'nav2_result'), (TaskResult.SUCCEEDED, 'nav2_result')])
    monkeypatch.setattr(manager, '_wait_navigation_attempt', lambda _: next(results))
    monkeypatch.setattr(manager, '_queue_target_has_path', lambda *a: True)
    assert manager._wait_navigation_with_recovery(2, 0, 0) == TaskResult.SUCCEEDED
    assert events == [('spin', -math.pi / 2)] * 4
    assert len(manager.navigator.goals) == 1


@pytest.mark.parametrize('fault', ['rear_unknown', 'front_unknown', 'front_only', 'invalid_angle'])
def test_clockwise_probe_never_starts_with_unobserved_rear_or_invalid_scan(monkeypatch, fault):
    manager = make_manager((0, 0, 0))
    events = prepare_clockwise_scan(manager, monkeypatch)
    scan = manager.server._last_scan
    if fault == 'rear_unknown':
        scan.ranges = [float('inf') if math.cos(scan.angle_min + i * scan.angle_increment) < -0.25 else r
                       for i, r in enumerate(scan.ranges)]
    elif fault == 'front_unknown':
        scan.ranges[len(scan.ranges) // 2] = float('inf')
    elif fault == 'front_only':
        scan.angle_min = -math.radians(100)
        scan.angle_increment = math.radians(200) / (len(scan.ranges) - 1)
    else:
        scan.angle_increment = float('nan')
    assert manager._clockwise_recovery_scan(280) == TaskResult.FAILED
    assert events == []
    assert manager.recovery_snapshot()['state'] == 'spin_skipped'


@pytest.mark.parametrize('fault', ['rejected', 'blocked', 'no_rotation', 'wrong_direction', 'translation', 'timeout', 'scan_stale'])
def test_clockwise_probe_stops_without_claiming_full_turn(monkeypatch, fault):
    manager = make_manager((0, 0, 0))
    events = prepare_clockwise_scan(manager, monkeypatch)
    stopped = []
    monkeypatch.setattr(manager, '_cancel_queue_nav_and_wait', lambda *a, **kw: stopped.append(True) or True)
    if fault == 'rejected':
        manager.navigator.spin = lambda **kw: False
    elif fault == 'blocked':
        manager.navigator.result = TaskResult.FAILED
    elif fault == 'no_rotation':
        manager.navigator.spin = lambda **kw: events.append(('spin', kw['spin_dist'])) or True
    elif fault == 'wrong_direction':
        manager.navigator.spin = lambda **kw: setattr(manager.navigator, 'pose', (0, 0, 0.2)) or True
    elif fault == 'translation':
        manager.navigator.spin = lambda **kw: setattr(manager.navigator, 'pose', (0.1, 0, -math.pi / 2)) or True
    elif fault == 'timeout':
        manager.navigator.isTaskComplete = lambda: False
    else:
        checks = iter([(True, ''), (False, 'scan_stale')])
        monkeypatch.setattr(manager, '_recovery_spin_health', lambda *args: next(checks))
    assert manager._clockwise_recovery_scan(280) == TaskResult.FAILED
    assert len([event for event in events if event[0] == 'spin']) <= 1
    assert stopped == [True]
    assert manager.recovery_snapshot()['state'] != 'spin_completed'
    assert all(msg.linear.x == 0 and msg.angular.z == 0 for msg in manager.cmd_vel_pub.messages)


def test_clockwise_probe_cancel_between_segments_stops_remaining_turns(monkeypatch):
    manager = make_manager((0, 0, 0))
    events = prepare_clockwise_scan(manager, monkeypatch)

    def new_scan(*args, **kwargs):
        manager._cancel_requested.set()
        return True

    monkeypatch.setattr(manager, '_wait_for_new_queue_scan', new_scan)
    assert manager._clockwise_recovery_scan(280) == TaskResult.CANCELED
    assert events == [('spin', -math.pi / 2)]


def test_clockwise_probe_requires_new_observation_after_each_segment(monkeypatch):
    manager = make_manager((0, 0, 0))
    events = prepare_clockwise_scan(manager, monkeypatch)
    monkeypatch.setattr(manager, '_wait_for_new_queue_scan', lambda *a, **kw: False)
    assert manager._clockwise_recovery_scan(280) == TaskResult.FAILED
    assert events == [('spin', -math.pi / 2)]


def test_clockwise_probe_does_not_start_after_budget_exhaustion(monkeypatch):
    manager = make_manager((0, 0, 0))
    events = prepare_clockwise_scan(manager, monkeypatch)
    assert manager._clockwise_recovery_scan(102) == TaskResult.FAILED
    assert events == []


def test_clockwise_probe_requires_cancel_confirmation(monkeypatch):
    manager = make_manager((0, 0, 0))
    prepare_clockwise_scan(manager, monkeypatch)
    manager.navigator.spin = lambda **kw: False
    monkeypatch.setattr(manager, '_cancel_queue_nav_and_wait', lambda *a, **kw: False)
    with pytest.raises(TimeoutError, match='did not stop'):
        manager._clockwise_recovery_scan(280)
    assert manager._navigation_failure[0] == 'NAV2_CANCEL_TIMEOUT'


def test_precision_failed_action_remeasures_xy_then_aligns_yaw(monkeypatch):
    manager = make_manager((0.144, 0, 1.318))
    recovery_clock(monkeypatch)
    manager.server.layered_recovery_enabled = True
    aligned = []

    def wait(*args, **kwargs):
        manager.navigator.pose = (0.126, 0, 1.318)
        return TaskResult.FAILED

    def align(*args, **kwargs):
        aligned.append(True)
        manager.navigator.pose = (0.126, 0, 0.02)
        return True

    monkeypatch.setattr(manager, '_wait_current_task_result', wait)
    monkeypatch.setattr(manager, '_direct_align_yaw', align)
    monkeypatch.setattr(manager, '_wait_navigation_with_recovery',
                        lambda *a, **kw: pytest.fail('位置已到达，不应再平移恢复'))
    assert manager._finalize_single_goal_pose(0, 0, 0) == TaskResult.SUCCEEDED
    assert aligned == [True]
    assert manager.navigator.cancel_count >= 1


@pytest.mark.parametrize('queue', [False, True])
def test_precision_failure_uses_shared_recovery_with_precise_tree_and_remaining_budget(monkeypatch, queue):
    manager = make_manager((0.2, 0, 0.3))
    now = recovery_clock(monkeypatch)
    manager.server.layered_recovery_enabled = True
    manager.server.queue_segment_final_timeout = 20
    manager.server.single_final_refine_timeout = 20
    calls = []
    monkeypatch.setattr(manager, '_wait_current_task_result', lambda *a, **kw: TaskResult.FAILED)

    def recover(x, y, theta, **kwargs):
        calls.append(kwargs)
        assert 100 < kwargs['deadline'] <= 120
        assert kwargs['behavior_tree'] == 'nav_precision.xml'
        manager.navigator.pose = (0.04, 0, 0.02)
        return TaskResult.SUCCEEDED

    monkeypatch.setattr(manager, '_wait_navigation_with_recovery', recover)
    result = (manager._finalize_queue_segment_pose_impl(1, 1, 0, 0, 0) if queue
              else manager._finalize_single_goal_pose(0, 0, 0))
    assert result == TaskResult.SUCCEEDED
    assert len(calls) == 1
    assert now['value'] < 120


@pytest.mark.parametrize('fault', ['cancel', 'action_active', 'pose_unhealthy', 'pose_nan', 'expired'])
def test_precision_never_recovers_before_safe_handoff_or_after_deadline(monkeypatch, fault):
    manager = make_manager((0.2, 0, 0))
    now = recovery_clock(monkeypatch)
    manager.server.layered_recovery_enabled = True
    monkeypatch.setattr(manager, '_wait_current_task_result', lambda *a, **kw: TaskResult.FAILED)
    monkeypatch.setattr(manager, '_wait_navigation_with_recovery',
                        lambda *a, **kw: pytest.fail('不满足交接条件时禁止重发目标'))
    if fault == 'cancel':
        manager._cancel_requested.set()
    elif fault == 'action_active':
        manager.navigator.isTaskComplete = lambda: False
    elif fault == 'pose_unhealthy':
        manager.server._check_navigation_pose_health = lambda **kw: (False, 'pose_stale')
    elif fault == 'pose_nan':
        manager.navigator.pose = (float('nan'), 0, 0)
    result = manager._wait_precision_navigation(
        'test', 0, 0, 0, 0.14, now['value'] if fault == 'expired' else now['value'] + 10)
    assert result == (TaskResult.CANCELED if fault == 'cancel' else TaskResult.FAILED)


def test_recovery_deadline_stops_even_continuous_motion(monkeypatch):
    manager = make_manager((0, 0, 0))
    now = recovery_clock(monkeypatch)
    manager.navigator.isTaskComplete = lambda: False
    manager.navigator.getCurrentPose = lambda: ((now['value'] - 100) * 0.2, 0, 0)
    monkeypatch.setattr(manager, '_recovery_health', lambda **kw: (True, ''))
    assert manager._wait_navigation_attempt(101) == (TaskResult.FAILED, 'recovery_budget_exhausted')
    assert now['value'] < 102


def test_precision_recovery_redispatch_keeps_tree_and_deadline(monkeypatch):
    manager = make_manager((0, 0, 0))
    prepare_recovery(manager, monkeypatch)
    deadlines = []
    results = iter([(TaskResult.FAILED, 'nav2_result'), (TaskResult.SUCCEEDED, 'nav2_result')])
    monkeypatch.setattr(manager, '_wait_navigation_attempt',
                        lambda deadline: deadlines.append(deadline) or next(results))
    monkeypatch.setattr(manager, '_recovery_target_has_path', lambda *a: True)
    assert manager._wait_navigation_with_recovery(
        2, 0, 0, deadline=115, behavior_tree='nav_precision.xml') == TaskResult.SUCCEEDED
    assert deadlines == [115, 115]
    assert manager.navigator.goals[0][1] == {'behavior_tree': 'nav_precision.xml'}


@pytest.mark.parametrize('fault', ['action', 'motion', 'cancel'])
def test_docking_handoff_refuses_unsettled_navigation(monkeypatch, fault):
    manager = make_manager((0, 0, 0))
    recovery_clock(monkeypatch)
    if fault == 'action':
        manager.navigator.isTaskComplete = lambda: False
    if fault == 'motion':
        manager.server._get_motion_snapshot = lambda: {'motion_action_active': True, 'cmd_vel_active': False}
    if fault == 'cancel':
        manager.server.state = RobotState.CANCELLING
    manager.server.home_dock_approach_enabled = False
    monkeypatch.setattr(manager, '_align_front_camera_yaw', lambda *a: pytest.fail('旧运动未结束不能对桩'))
    assert manager._prepare_home_docking_pose({'x': 0, 'y': 0, 'theta': 0}) == (
        TaskResult.CANCELED if fault == 'cancel' else TaskResult.FAILED)


def test_precision_cancellation_is_preserved_by_task_runner(monkeypatch):
    manager = make_manager((0, 0, 0))
    recovery_clock(monkeypatch)
    monkeypatch.setattr(manager, '_finalize_single_goal_pose', lambda *a, **kw: TaskResult.CANCELED)
    manager.run_navigation_task('SINGLE', {'x': 0, 'y': 0, 'theta': 0})
    assert manager.get_task_result()['status'] == 'CANCELED'


def test_go_home_preserves_specific_handoff_failure(monkeypatch):
    manager = make_manager((0, 0, 0))
    recovery_clock(monkeypatch)

    def prepare(_):
        manager._go_home_failure = ('NAV2_CANCEL_TIMEOUT', 'still running')
        return TaskResult.FAILED

    monkeypatch.setattr(manager, '_prepare_home_docking_pose', prepare)
    assert manager._complete_go_home_docking({}) == TaskResult.FAILED
    assert manager._go_home_failure[0] == 'NAV2_CANCEL_TIMEOUT'


def test_repeated_data_errors_do_not_consume_obstacle_attempts(monkeypatch):
    manager = make_manager((0, 0, 0))
    events = prepare_recovery(manager, monkeypatch)
    manager.server._nav2_failure_kind = lambda: 'data'
    results = iter([(TaskResult.FAILED, 'nav2_result')] * 6 + [(TaskResult.SUCCEEDED, 'nav2_result')])
    monkeypatch.setattr(manager, '_wait_navigation_attempt', lambda _: next(results))
    monkeypatch.setattr(manager, '_queue_target_has_path', lambda *a: True)
    monkeypatch.setattr(manager, '_clockwise_recovery_scan', lambda *a: pytest.fail('数据错误不得触发运动脱困'))
    assert manager._wait_navigation_with_recovery(2, 0, 0) == TaskResult.SUCCEEDED
    assert len(manager.navigator.goals) == 6
    assert events == []
    assert manager.recovery_snapshot()['level'] == 0


def test_unavailable_data_budget_expires_without_claiming_unreachable(monkeypatch):
    manager = make_manager((0, 0, 0))
    events = prepare_recovery(manager, monkeypatch)
    monkeypatch.setattr(manager, '_wait_navigation_attempt', lambda _: (TaskResult.FAILED, 'data_unavailable'))
    monkeypatch.setattr(manager, '_recovery_health', lambda **kw: (False, 'controller_tf_unavailable'))
    assert manager._wait_navigation_with_recovery(2, 0, 0, deadline=105) == TaskResult.FAILED
    assert manager._navigation_failure[0] == 'NAV2_DATA_UNAVAILABLE'
    assert manager.navigator.goals == []
    assert events == []


def test_person_leaving_resumes_current_target_without_skipping(monkeypatch):
    manager = make_manager((0, 0, 0))
    events = prepare_recovery(manager, monkeypatch)
    results = iter([(TaskResult.FAILED, 'nav2_result'), (TaskResult.SUCCEEDED, 'nav2_result')])
    monkeypatch.setattr(manager, '_wait_navigation_attempt', lambda _: next(results))
    monkeypatch.setattr(manager, '_queue_target_has_path', lambda *a: True)
    monkeypatch.setattr(manager, '_recovery_obstacle_present', lambda: False)

    def stop():
        manager.server._scan_generation += 1

    monkeypatch.setattr(manager, '_stop_direct_cmd', stop)
    assert manager._wait_navigation_with_recovery(2, 0, 0) == TaskResult.SUCCEEDED
    assert [args for args, kwargs in manager.navigator.goals] == [(2, 0, 0)]
    assert events == []


def test_path_reopens_at_last_check_prevents_unreachable_result(monkeypatch):
    manager = make_manager((0, 0, 0))
    prepare_recovery(manager, monkeypatch)
    manager.server._nav2_failure_kind = lambda: 'path'
    results = iter([(TaskResult.FAILED, 'nav2_result'), (TaskResult.SUCCEEDED, 'nav2_result')])
    monkeypatch.setattr(manager, '_wait_navigation_attempt', lambda _: next(results))
    calls = []

    def path(*args):
        calls.append(True)
        return len(calls) >= 4

    monkeypatch.setattr(manager, '_queue_target_has_path', path)
    assert manager._wait_navigation_with_recovery(2, 0, 0) == TaskResult.SUCCEEDED
    assert len(calls) >= 4
    assert manager._navigation_failure is None


def test_map_health_must_be_checked_after_planning_result(monkeypatch):
    manager = make_manager((0, 0, 0))
    prepare_recovery(manager, monkeypatch)
    state = {'healthy': True}
    monkeypatch.setattr(manager, '_recovery_health', lambda **kw: (state['healthy'], 'global_map_stale'))

    def plan(*args):
        state['healthy'] = False
        return False

    monkeypatch.setattr(manager, '_queue_target_has_path', plan)
    with pytest.raises(TimeoutError):
        manager._recovery_target_has_path(2, 0, 0, 105)
    assert manager._navigation_failure[0] in {'NAV2_DATA_UNAVAILABLE', 'NAVIGATION_HEALTH_UNAVAILABLE'}


def test_revisit_without_new_path_does_not_depart_or_start_full_recovery(monkeypatch):
    manager = make_manager((2, 0, 0))
    events = []
    monkeypatch.setattr(manager, '_wait_recovery_data_ready',
                        lambda deadline: events.append('health') or TaskResult.SUCCEEDED)
    monkeypatch.setattr(manager, '_recovery_target_has_path',
                        lambda *args: events.append('path') or False)
    manager.server._ensure_undocked = lambda: events.append('departure') or True
    monkeypatch.setattr(manager, '_wait_navigation_with_recovery',
                        lambda *args: pytest.fail('无路补访不能重复完整恢复'))
    manager.run_navigation_task('SINGLE', {'x': 4, 'y': 0, 'revisit': True})
    assert events == ['health', 'path']
    assert manager.navigator.goals == []
    assert manager.server.finished[-1] == (TaskResult.FAILED, 'SINGLE')
    assert manager.get_task_result()['reason_code'] == 'GOAL_UNREACHABLE'


def test_revisit_with_new_path_continues_navigation(monkeypatch):
    manager = make_manager((2, 0, 0))
    manager.server.layered_recovery_enabled = True
    events = []
    monkeypatch.setattr(manager, '_wait_recovery_data_ready',
                        lambda deadline: events.append('health') or TaskResult.SUCCEEDED)
    monkeypatch.setattr(manager, '_recovery_target_has_path',
                        lambda *args: events.append('path') or True)
    manager.server._ensure_undocked = lambda: events.append('departure') or True
    monkeypatch.setattr(manager, '_wait_navigation_with_recovery',
                        lambda *args: events.append('navigate') or TaskResult.FAILED)
    manager.run_navigation_task('SINGLE', {'x': 4, 'y': 0, 'revisit': True})
    assert events == ['health', 'path', 'departure', 'navigate']
    assert len(manager.navigator.goals) == 1
    assert (manager.get_task_result() or {}).get('reason_code') != 'GOAL_UNREACHABLE'


@pytest.mark.parametrize('failure', ['health', 'planner_timeout', 'cancel'])
def test_revisit_system_failure_and_cancel_are_never_no_path(monkeypatch, failure):
    manager = make_manager((2, 0, 0))
    events = []

    def health(deadline):
        if failure == 'health':
            manager._set_navigation_failure('NAV2_DATA_UNAVAILABLE', 'consumer unavailable')
            return TaskResult.FAILED
        return TaskResult.SUCCEEDED

    def path(*args):
        events.append('path')
        if failure == 'planner_timeout':
            raise TimeoutError('planner did not respond')
        manager._cancel_requested.set()
        return False

    monkeypatch.setattr(manager, '_wait_recovery_data_ready', health)
    monkeypatch.setattr(manager, '_recovery_target_has_path', path)
    manager.server._ensure_undocked = lambda: pytest.fail('预检失败不能开始离桩')
    manager.run_navigation_task('SINGLE', {'x': 4, 'y': 0, 'revisit': True})
    assert manager.navigator.goals == []
    result = manager.get_task_result()
    if failure == 'cancel':
        assert result['status'] == 'CANCELED'
    else:
        assert result['reason_code'] == 'NAV2_DATA_UNAVAILABLE'
    assert result.get('reason_code') != 'GOAL_UNREACHABLE'
    assert events == ([] if failure == 'health' else ['path'])


@pytest.mark.parametrize('value', ['true', 1, None, {}])
def test_http_revisit_flag_requires_boolean(value):
    from flask import Flask, request, jsonify

    manager = make_manager((0, 0, 0))
    manager.start_single = lambda *args: pytest.fail('无效标记不能下发导航')
    server = types.SimpleNamespace(
        task_manager=manager, _navigation_request_allowed=lambda: True,
        _depth_required_navigation_error=lambda: None,
        _localization_required_navigation_error=lambda context: None)
    handler = load_http_server_method('_handle_navigate_to_pose', request=request, jsonify=jsonify)
    app = Flask(__name__)
    with app.test_request_context('/navigate', method='POST', json={
            'pose': {'x': 4, 'y': 0, 'revisit': value}}):
        response, status = handler(server)
        assert status == 400 and response.json['accepted'] is False


def test_revisit_flag_is_part_of_attempt_identity():
    manager = make_manager((0, 0, 0))
    payload = {'task_id': 'task', 'attempt_id': 'revisit', 'pose': {'x': 4, 'y': 0, 'revisit': True}}
    assert manager._claim_task({**payload, 'request_pose': payload['pose'], 'task_kind': 'NAVIGATION'})
    assert manager.request_replay(payload, 'NAVIGATION')[1] == 200
    changed = {**payload, 'pose': {'x': 4, 'y': 0}}
    assert manager.request_replay(changed, 'NAVIGATION')[0]['error_code'] == 'ATTEMPT_CONFLICT'


@pytest.mark.parametrize('value', ['invalid', 1, [1]])
def test_http_navigation_pose_requires_dictionary(value):
    from flask import Flask, request, jsonify

    manager = make_manager((0, 0, 0))
    manager.start_single = lambda *args: pytest.fail('无效点位不能下发导航')
    server = types.SimpleNamespace(
        task_manager=manager, _navigation_request_allowed=lambda: True,
        _depth_required_navigation_error=lambda: None,
        _localization_required_navigation_error=lambda context: None)
    handler = load_http_server_method('_handle_navigate_to_pose', request=request, jsonify=jsonify)
    app = Flask(__name__)
    with app.test_request_context('/navigate', method='POST', json={
            'pose': value}):
        response, status = handler(server)
        assert status == 400 and response.json['accepted'] is False


def test_navigation_pose_is_part_of_attempt_identity():
    manager = make_manager((0, 0, 0))
    payload = {'task_id': 'task', 'attempt_id': 'attempt', 'pose': {'x': 4, 'y': 0}}
    assert manager._claim_task({**payload, 'request_pose': payload['pose'], 'task_kind': 'NAVIGATION'})
    assert manager.request_replay(payload, 'NAVIGATION')[1] == 200
    changed = {**payload, 'pose': {'x': 5, 'y': 0}}
    assert manager.request_replay(changed, 'NAVIGATION')[0]['error_code'] == 'ATTEMPT_CONFLICT'
