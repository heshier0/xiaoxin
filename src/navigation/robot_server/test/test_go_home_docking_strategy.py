import math
import sys
import types
import xml.etree.ElementTree as ET
from enum import Enum
from pathlib import Path

if "geometry_msgs.msg" not in sys.modules:
    geometry_msgs = types.ModuleType("geometry_msgs")
    geometry_msgs.msg = types.ModuleType("geometry_msgs.msg")

    class PoseStamped:
        pass

    class Twist:
        def __init__(self):
            self.linear = types.SimpleNamespace(x=0.0)
            self.angular = types.SimpleNamespace(z=0.0)

    geometry_msgs.msg.PoseStamped = PoseStamped
    geometry_msgs.msg.Twist = Twist
    sys.modules["geometry_msgs"] = geometry_msgs
    sys.modules["geometry_msgs.msg"] = geometry_msgs.msg

from robot_server.navigation_task_manager import (
    NavigationTaskManager,
    is_near_docked_pose,
)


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
        self.home_dock_approach_distance = 0.80
        self.home_dock_approach_enabled = True
        self.home_dock_approach_retries = 0
        self.home_dock_approach_timeout = 1.0
        self.home_dock_final_timeout = 1.0
        self.home_dock_yaw_tolerance = 0.10
        self.home_dock_direct_align_timeout = 1.0
        self.home_dock_direct_align_min_speed = 0.035
        self.home_dock_direct_align_max_speed = 0.18
        self.home_dock_direct_control_radius = 1.20
        self.home_dock_back_in_standoff = 0.45
        self.home_dock_back_in_y_tolerance = 0.035
        self.home_dock_back_in_standoff_tolerance = 0.05
        self.home_dock_back_in_yaw_tolerance = 0.06
        self.home_dock_back_in_align_timeout = 1.0
        self.home_dock_back_in_align_min_speed = 0.025
        self.home_dock_back_in_align_max_speed = 0.12
        self.home_dock_back_in_line_align_attempts = 1
        self.home_dock_direct_step = 0.025
        self.queue_departure_min_distance = 0.15
        self.queue_start_skip_distance = 0.05
        self.queue_home_proximity_distance = 0.45
        self.queue_home_yaw_tolerance = 0.75
        self.queue_departure_enabled = False
        self.queue_home_landing_tolerance = 0.25
        self.queue_home_landing_skip_yaw = True
        self.queue_home_landing_skip_anchor = True
        self.queue_home_landing_skip_final_refine = True
        self.queue_segment_arrival_tolerance = 0.08
        self.queue_segment_final_yaw_tolerance = 0.08
        self.queue_segment_final_timeout = 1.0
        self.queue_segment_final_stable_hold = 0.0
        self.queue_segment_xy_fail_tolerance = 0.80
        self.queue_final_align_min_speed = 0.035
        self.queue_final_align_max_speed = 0.16
        self.queue_final_direct_yaw_gain = 0.35
        self.queue_final_align_expected_speed = 0.12
        self.queue_final_align_timeout_margin = 5.0
        self.queue_final_align_max_timeout = 24.0
        self.queue_segment_anchor_enabled = True
        self.post_goal_refine_enabled = True
        self.single_approach_bearing_enabled = False
        self.go_home_behavior_tree = "go_home.xml"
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
        self.single_final_align_min_speed = 0.02
        self.single_final_align_max_speed = 0.08
        self.single_final_direct_yaw_gain = 0.14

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
        self.state = RobotState.IDLE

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


def test_home_pre_dock_is_behind_tag0_open_side():
    manager = make_manager((0.0, 0.0, 0.0))

    x, y, yaw = manager._home_dock_approach_pose(
        {"x": 0.25, "y": 0.08, "theta": math.pi})

    assert x == pytest_approx(1.05)
    assert y == pytest_approx(0.08)
    assert yaw == pytest_approx(math.pi)


def test_back_in_frame_uses_tag0_local_axes_and_yaw_plus_pi():
    manager = make_manager((0.0, 0.0, 0.0))
    tag_pose = {"x": 0.25, "y": 0.08, "theta": math.pi}

    assert manager._home_back_in_yaw(math.pi) == pytest_approx(0.0)

    sx, sy, syaw = manager._home_back_in_staging_pose(tag_pose)
    assert sx == pytest_approx(0.70)
    assert sy == pytest_approx(0.08)
    assert syaw == pytest_approx(0.0)

    longitudinal, lateral, yaw_error = manager._home_dock_frame_error(
        sx, sy, syaw, tag_pose)
    assert longitudinal == pytest_approx(-0.45)
    assert lateral == pytest_approx(0.0)
    assert yaw_error == pytest_approx(0.0)


def test_prepare_home_docking_pose_uses_nav2_before_direct_align_inside_direct_zone(monkeypatch):
    manager = make_manager((0.25, 0.08, math.pi))
    called = {"align": 0, "heading": 0}

    def align_from_any_pose(pose):
        called["align"] += 1
        return True

    def align_heading(*_args, **_kwargs):
        called["heading"] += 1
        return True

    monkeypatch.setattr(manager, "_direct_home_dock_align_from_any_pose", align_from_any_pose)
    monkeypatch.setattr(manager, "_direct_align_yaw", align_heading)

    result = manager._prepare_home_docking_pose({"x": 0.25, "y": 0.08, "theta": math.pi})

    assert result == TaskResult.SUCCEEDED
    assert manager.navigator.cancel_count == 1
    assert len(manager.navigator.goals) == 1
    args, kwargs = manager.navigator.goals[0]
    assert kwargs["behavior_tree"] == "go_home.xml"
    assert args[0] == pytest_approx(1.05)
    assert args[1] == pytest_approx(0.08)
    assert called["heading"] == 1
    assert called["align"] == 1


def test_go_home_virtual_approach_uses_travel_bearing_not_dock_yaw(monkeypatch):
    manager = make_manager((-1.60, -1.61, 0.0))
    tag0 = {"x": 0.25, "y": 0.08, "theta": math.pi}
    called = {"align": 0, "heading": []}

    def align_from_any_pose(pose):
        called["align"] += 1
        return True

    def align_heading(target_theta, *_args, **_kwargs):
        called["heading"].append(target_theta)
        return True

    monkeypatch.setattr(manager, "_direct_home_dock_align_from_any_pose", align_from_any_pose)
    monkeypatch.setattr(manager, "_direct_align_yaw", align_heading)

    result = manager._prepare_home_docking_pose(tag0)

    assert result == TaskResult.SUCCEEDED
    assert called["align"] == 1
    assert len(manager.navigator.goals) == 1
    args, kwargs = manager.navigator.goals[0]
    assert kwargs["behavior_tree"] == "go_home.xml"
    assert args[0] == pytest_approx(1.05)
    assert args[1] == pytest_approx(0.08)
    expected_yaw = math.atan2(0.08 - (-1.61), 1.05 - (-1.60))
    assert args[2] == pytest_approx(expected_yaw)
    assert abs(args[2] - math.pi) > 1.0
    assert called["heading"] == [pytest_approx(expected_yaw)]


def test_go_home_pre_heading_timeout_continues_to_nav2_handoff(monkeypatch):
    manager = make_manager((0.10, -0.52, 2.16))
    tag0 = {"x": 0.25, "y": 0.08, "theta": math.pi}
    called = {"align": 0, "heading": 0}

    def align_heading(*_args, **_kwargs):
        called["heading"] += 1
        return False

    def align_from_any_pose(pose):
        called["align"] += 1
        return True

    monkeypatch.setattr(manager, "_direct_align_yaw", align_heading)
    monkeypatch.setattr(manager, "_direct_home_dock_align_from_any_pose", align_from_any_pose)

    result = manager._prepare_home_docking_pose(tag0)

    assert result == TaskResult.SUCCEEDED
    assert called["heading"] == 1
    assert called["align"] == 1
    assert len(manager.navigator.goals) == 1


def test_go_home_pre_heading_timeout_scales_with_initial_yaw_error(monkeypatch):
    manager = make_manager((0.10, -0.52, 2.16))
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
    monkeypatch.setattr(manager, "_direct_home_dock_align_from_any_pose", lambda _pose: True)

    result = manager._prepare_home_docking_pose(tag0)

    assert result == TaskResult.SUCCEEDED
    assert len(calls) == 1
    assert calls[0]["label"] == "Go-home approach heading"
    assert calls[0]["timeout"] > 12.0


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


def test_close_to_dock_facing_tag0_backs_away_before_turning(monkeypatch):
    tag0 = {"x": 0.2495, "y": 0.0835, "theta": math.pi}
    manager = make_manager((0.4345, 0.1245, 3.099))
    manager.server.home_dock_back_in_line_align_attempts = 2
    calls = []
    ready_checks = {"count": 0}

    def verify_ready(_pose, log=True):
        ready_checks["count"] += 1
        return ready_checks["count"] > 1

    def fail_align(*_args, **_kwargs):
        raise AssertionError("should back away before turning in tight dock zone")

    def backup(distance, speed, label):
        calls.append(("backup", distance, speed, label))
        return True

    monkeypatch.setattr(manager, "_verify_home_back_in_ready", verify_ready)
    monkeypatch.setattr(manager, "_direct_align_yaw", fail_align)
    monkeypatch.setattr(manager, "_direct_backup", backup)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep",
        lambda _duration: None)

    assert manager._direct_home_dock_align_from_any_pose(tag0) is True
    assert calls
    assert calls[0][0] == "backup"
    assert calls[0][1] > 0.0
    assert "escape" in calls[0][3]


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
    manager.server.docking_client = types.SimpleNamespace(
        start_docking_aligned=lambda: docking_calls.append("start") or True,
        get_status=lambda: "CHARGING",
    )

    monkeypatch.setattr(
        manager, "_prepare_home_docking_pose", lambda _pose: TaskResult.SUCCEEDED)
    monkeypatch.setattr(manager, "_verify_home_back_in_ready", lambda _pose: True)
    monkeypatch.setattr(
        "robot_server.navigation_task_manager.time.sleep", lambda _duration: None)

    result = manager._complete_go_home_docking(home_pose)

    assert result == TaskResult.SUCCEEDED
    assert docking_calls == ["start"]
    assert manager.server.state == RobotState.CHARGING
    assert manager.server.docking_bypass is False


def test_home_landing_finalize_accepts_xy_without_yaw_alignment():
    manager = make_manager((0.39, 0.08, 0.0))
    manager.server.navigator.pose = (0.39, 0.08, 0.0)

    result = manager._finalize_queue_segment_pose(
        2, 2, 0.25, 0.08, math.pi, tag="__home_landing__",
        waypoint={"home_landing": True, "skip_yaw_finalize": True})

    assert result == TaskResult.SUCCEEDED
    assert manager.navigator.goals == []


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
        lambda *args: TaskResult.SUCCEEDED)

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
        lambda *args: TaskResult.SUCCEEDED)

    manager.run_navigation_task(
        "SINGLE",
        {"x": 1.0, "y": 2.0, "theta": 0.3, "tag": "tag_4"})

    assert manager.server.single_self_localization_calls == [(1.0, 2.0, 0.3)]
    assert manager.server.single_self_localization_tag == "tag_4"
    assert manager.server.finished[-1] == (TaskResult.SUCCEEDED, "SINGLE")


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
        lambda _duration: now.update(value=99.0))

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
        lambda *args: TaskResult.SUCCEEDED)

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


def pytest_approx(value):
    import pytest

    return pytest.approx(value, abs=1e-3)
