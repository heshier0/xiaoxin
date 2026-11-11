import ast
from contextlib import contextmanager
import math
from pathlib import Path
import threading
from types import SimpleNamespace

import pytest

from test_go_home_docking_strategy import (
    NavigationTaskManager, TaskResult, make_manager, prepare_recovery, recovery_clock,
    make_full_scan, load_http_server_method,
)


@pytest.mark.parametrize('motion', ['yaw', 'rocking'])
def test_repeated_motion_inside_same_area_does_not_hide_stall(monkeypatch, motion):
    manager = make_manager((0.0, 0.0, 0.0))
    clock = recovery_clock(monkeypatch)
    monkeypatch.setattr(manager, '_recovery_health', lambda: (True, ''))
    manager.navigator.isTaskComplete = lambda: False
    manager.navigator.getCurrentPose = lambda: (
        0.10 * (-1 if int(clock['value']) % 2 else 1) if motion == 'rocking' else 0.0,
        0.0, 0.25 * (-1 if int(clock['value']) % 2 else 1))
    assert manager._wait_navigation_attempt(None) == (TaskResult.FAILED, 'stalled')
    assert clock['value'] <= 142.0


def test_single_large_heading_alignment_is_allowed_to_finish(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    clock = recovery_clock(monkeypatch)
    monkeypatch.setattr(manager, '_recovery_health', lambda: (True, ''))
    manager.navigator.getCurrentPose = lambda: (0.0, 0.0, (clock['value'] - 100.0) * 0.18)
    manager.navigator.isTaskComplete = lambda: clock['value'] >= 118.0
    assert manager._wait_navigation_attempt(None)[0] == TaskResult.SUCCEEDED


def test_normal_return_along_previously_visited_corridor_is_not_oscillation(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    clock = recovery_clock(monkeypatch)
    monkeypatch.setattr(manager, '_recovery_health', lambda: (True, ''))
    manager.navigator.getCurrentPose = lambda: (
        (clock['value'] - 100.0) * 0.1 if clock['value'] < 150.0 else
        5.0 - (clock['value'] - 150.0) * 0.1, 0.0, 0.0)
    manager.navigator.isTaskComplete = lambda: clock['value'] >= 205.0
    assert manager._wait_navigation_attempt(None)[0] == TaskResult.SUCCEEDED


def test_cancel_confirmation_failure_cannot_report_navigation_success(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    prepare_recovery(manager, monkeypatch)
    monkeypatch.setattr(manager, '_wait_navigation_attempt', lambda _: (TaskResult.SUCCEEDED, 'nav2_result'))
    monkeypatch.setattr(manager, '_cancel_queue_nav_and_wait', lambda *a, **k: False)
    assert manager._wait_navigation_with_recovery(2.0, 0.0, 0.0) == TaskResult.FAILED
    assert manager._navigation_failure[0] == 'NAV2_CANCEL_TIMEOUT'


def pose_message():
    return SimpleNamespace(header=SimpleNamespace(frame_id='', stamp=None),
                           pose=SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0),
                                                orientation=SimpleNamespace(z=0.0, w=1.0)))


@pytest.mark.parametrize('front_only,obstacle_left,mode', [
    (False, False, 'normal'), (True, False, 'normal'), (True, True, 'normal'),
    (True, False, 'first_execution_fails'), (True, False, 'partial_progress'),
    (True, False, 'wide_candidate'), (True, False, 'map_jump')])
def test_local_exit_uses_validated_path_with_rpp_and_leaves_original_goal_to_caller(monkeypatch, front_only, obstacle_left, mode):
    manager = make_manager((0.0, 0.0, 0.0))
    prepare_recovery(manager, monkeypatch)
    module = __import__(NavigationTaskManager.__module__, fromlist=['PoseStamped'])
    monkeypatch.setattr(module, 'PoseStamped', pose_message)
    manager.server._last_scan = make_full_scan()
    if front_only:
        manager.server._last_scan.angle_min = -math.radians(100)
        manager.server._last_scan.angle_increment = math.radians(200) / (len(manager.server._last_scan.ranges) - 1)
    if obstacle_left:
        scan = manager.server._last_scan
        dx, dy = 1.0 - 0.29374, -(0.6 + 0.003)
        ray = round((math.atan2(dy, dx) - scan.angle_min) / scan.angle_increment)
        scan.ranges[ray] = math.hypot(dx, dy)
    manager.server._last_scan_monotonic = 99.9
    manager.navigator.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None))
    plans, followed = [], []
    odom = {'pose': (0.0, 0.0, 0.0)}
    manager._get_latest_odom_pose = lambda **kwargs: odom['pose']

    def plan(start, end, **kwargs):
        plans.append((start, end, kwargs))
        if mode == 'wide_candidate' and end.pose.position.x <= 1.0:
            return None
        points = []
        for i in range(11):
            point = pose_message()
            point.pose.position.x = start.pose.position.x + (end.pose.position.x - start.pose.position.x) * i / 10
            point.pose.position.y = start.pose.position.y + (end.pose.position.y - start.pose.position.y) * i / 10
            points.append(point)
        return SimpleNamespace(poses=points)

    manager.navigator.getPath = plan

    def follow(path, **kwargs):
        followed.append((path, kwargs))
        if mode == 'first_execution_fails' and len(followed) == 1:
            return True
        end = path.poses[-1].pose.position
        manager.navigator.pose = (end.x, end.y, 0.0)
        if mode != 'map_jump':
            odom['pose'] = manager.navigator.pose
        return True

    manager.navigator.followPath = follow
    if mode in {'first_execution_fails', 'partial_progress'}:
        manager._wait_navigation_attempt = lambda _: (
            TaskResult.FAILED if mode == 'partial_progress' or len(followed) == 1
            else TaskResult.SUCCEEDED, 'nav2_result')
    if mode == 'map_jump':
        assert not manager._recovery_local_exit(2.0, 0.0, 0.0, 180.0)
        assert manager.navigator.cancel_count > 0
        return
    assert manager._recovery_local_exit(2.0, 0.0, 0.0, 180.0)
    expected_plans = 4 if mode == 'first_execution_fails' else 6 if mode == 'wide_candidate' else 3 if obstacle_left else 2
    assert len(plans) == expected_plans
    assert len(followed) == (2 if mode == 'first_execution_fails' else 1)
    if mode == 'wide_candidate':
        assert followed[0][0].poses[-1].pose.position.x == pytest.approx(1.4)
    assert followed[0][0] is not None
    assert followed[0][1]['controller_id'] == 'FollowPath'
    assert plans[-1][1].pose.position.x == 2.0
    if obstacle_left:
        assert followed[0][0].poses[-1].pose.position.y < 0.0
    assert not manager.navigator.goals


def test_continuous_collision_stop_triggers_recovery_before_stall_timeout(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    clock = recovery_clock(monkeypatch)
    monkeypatch.setattr(manager, '_recovery_health', lambda: (True, ''))

    def running():
        manager.server._motion_safety_status = {
            'blocked': True, 'reason': 'collision_stop', 'received': clock['value']}
        return False

    manager.navigator.isTaskComplete = running
    assert manager._wait_navigation_attempt(None) == (TaskResult.FAILED, 'motion_blocked')
    assert 102.0 <= clock['value'] <= 103.0


def test_one_transient_collision_stop_does_not_cancel_normal_navigation(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    clock = recovery_clock(monkeypatch)
    monkeypatch.setattr(manager, '_recovery_health', lambda: (True, ''))
    manager.server._motion_safety_status = {'blocked': True, 'reason': 'collision_stop', 'received': 100.0}
    manager.navigator.isTaskComplete = lambda: clock['value'] >= 104.0
    assert manager._wait_navigation_attempt(None)[0] == TaskResult.SUCCEEDED


def test_blocked_yaw_is_preserved_before_cancel_clears_safety_status(monkeypatch):
    manager = make_manager((0, 0, 0))
    clock = recovery_clock(monkeypatch)
    monkeypatch.setattr(manager, '_recovery_health', lambda: (True, ''))

    def running():
        manager.server._motion_safety_status = {
            'blocked': True, 'reason': 'rotation sweep occupied',
            'requested_vx': 0.0, 'requested_wz': -0.18, 'received': clock['value']}
        return False

    manager.navigator.isTaskComplete = running
    assert manager._wait_navigation_attempt(None)[1] == 'motion_blocked'
    manager.server._motion_safety_status = {'blocked': False}
    assert manager._recovery_blocked_motion['requested_wz'] == -0.18


def test_turn_recovery_checks_swept_side_instead_of_front_corridor(monkeypatch):
    manager = make_manager((0, 0, 0))
    recovery_clock(monkeypatch)
    scan = make_full_scan()
    manager.server._last_scan = scan
    manager._recovery_blocked_motion = {'requested_vx': 0.0, 'requested_wz': -0.18}
    monkeypatch.setattr(manager, '_queue_front_obstacle_distance', lambda **kwargs: None)
    dx, dy = -0.20 - 0.29374, -(0.37 + 0.003)
    ray = round((math.atan2(dy, dx) - scan.angle_min) / scan.angle_increment)
    scan.ranges[ray] = math.hypot(dx, dy)
    assert manager._recovery_obstacle_present()
    scan.ranges[ray] = 3.0
    assert not manager._recovery_obstacle_present()
    scan.ranges = [float('inf')] * len(scan.ranges)
    assert manager._recovery_obstacle_present()


def test_forward_recovery_uses_the_same_sweep_and_front_start_as_final_filter(monkeypatch):
    manager = make_manager((0, 0, 0))
    recovery_clock(monkeypatch)
    scan = make_full_scan()
    manager.server._last_scan = scan
    manager._recovery_blocked_motion = {'requested_vx': 0.3, 'requested_wz': 0.0}
    boundaries = []
    monkeypatch.setattr(manager, '_queue_front_obstacle_distance',
                        lambda **kwargs: boundaries.append(kwargs) or None)
    def put_point(message, x, y):
        dx, dy = x - 0.29374, -(y + 0.003)
        index = round((math.atan2(dy, dx) - message.angle_min) / message.angle_increment)
        message.ranges[index] = math.hypot(dx, dy)
    put_point(scan, 0.275, -0.18)
    put_point(scan, 0.294, -0.325)
    assert not manager._recovery_obstacle_present()
    assert boundaries[-1]['min_x'] == 0.38 and boundaries[-1]['min_points'] == 4
    put_point(scan, 0.55, 0.0)
    assert manager._recovery_obstacle_present()


def test_execution_failure_stops_queue_without_marking_next_patrol_point_unreachable():
    manager = make_manager((0, 0, 0))
    manager._navigation_failure = ('NAV2_SYSTEM_ERROR', 'No safe forward action')
    manager.server.queue_continue_on_segment_failure = True
    summary = {'completed': [], 'failed': [], 'skipped': [], 'total': 5}
    assert not manager._queue_skip_or_fail_segment(
        1, 5, {'tag': 'tag_4'}, TaskResult.FAILED, summary, 1, 'No safe forward action')
    assert len(summary['failed']) == 1 and not summary['skipped']


def test_unchanged_blocked_motion_never_redispatches_same_goal(monkeypatch):
    manager = make_manager((0, 0, 0))
    prepare_recovery(manager, monkeypatch)
    monkeypatch.setattr(manager, '_wait_navigation_attempt', lambda _: (TaskResult.FAILED, 'motion_blocked'))
    monkeypatch.setattr(manager, '_recovery_obstacle_present', lambda: True)
    monkeypatch.setattr(manager, '_queue_target_has_path', lambda *args: True)
    monkeypatch.setattr(manager, '_recovery_local_exit', lambda *args: False)
    assert manager._wait_navigation_with_recovery(2, 0, 0) == TaskResult.FAILED
    assert manager.navigator.goals == []
    assert manager._navigation_failure[0] == 'NAV2_SYSTEM_ERROR'


def test_changed_blocked_motion_retries_once_after_fresh_clear_samples(monkeypatch):
    manager = make_manager((0, 0, 0))
    prepare_recovery(manager, monkeypatch)
    import robot_server.navigation_task_manager as module
    results = iter([(TaskResult.FAILED, 'motion_blocked'), (TaskResult.SUCCEEDED, 'nav2_result')])
    monkeypatch.setattr(manager, '_wait_navigation_attempt', lambda _: next(results))
    monkeypatch.setattr(manager, '_recovery_obstacle_present', lambda: module.time.monotonic() < 112)
    monkeypatch.setattr(manager, '_queue_target_has_path', lambda *args: True)
    monkeypatch.setattr(manager, '_recovery_local_exit', lambda *args: False)
    monkeypatch.setattr(manager, '_stop_direct_cmd', lambda: setattr(
        manager.server, '_scan_generation', manager.server._scan_generation + 1))
    assert manager._wait_navigation_with_recovery(2, 0, 0) == TaskResult.SUCCEEDED
    assert len(manager.navigator.goals) == 1


def test_clear_front_scan_does_not_erase_repeated_motion_failures(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    prepare_recovery(manager, monkeypatch)
    results = iter([(TaskResult.FAILED, 'motion_blocked')] * 2 + [(TaskResult.SUCCEEDED, 'nav2_result')])
    monkeypatch.setattr(manager, '_wait_navigation_attempt', lambda _: next(results))
    monkeypatch.setattr(manager, '_recovery_obstacle_present', lambda: False)
    monkeypatch.setattr(manager, '_queue_target_has_path', lambda *args: True)
    attempts = []
    monkeypatch.setattr(manager, '_recovery_local_exit', lambda *args: attempts.append(True) or False)
    monkeypatch.setattr(manager, '_stop_direct_cmd', lambda: setattr(
        manager.server, '_scan_generation', manager.server._scan_generation + 1))
    assert manager._wait_navigation_with_recovery(2.0, 0.0, 0.0) == TaskResult.SUCCEEDED
    assert attempts == [True]


def test_local_exit_success_replans_original_goal_without_another_spin(monkeypatch):
    manager = make_manager((0.0, 0.0, 0.0))
    prepare_recovery(manager, monkeypatch)
    results = iter([(TaskResult.FAILED, 'motion_blocked')] * 2 + [(TaskResult.SUCCEEDED, 'nav2_result')])
    monkeypatch.setattr(manager, '_wait_navigation_attempt', lambda _: next(results))
    monkeypatch.setattr(manager, '_recovery_obstacle_present', lambda: False)
    monkeypatch.setattr(manager, '_queue_target_has_path', lambda *args: True)
    monkeypatch.setattr(manager, '_stop_direct_cmd', lambda: setattr(
        manager.server, '_scan_generation', manager.server._scan_generation + 1))
    spins = []
    monkeypatch.setattr(manager, '_clockwise_recovery_scan', lambda *args: spins.append(True) or TaskResult.FAILED)

    def exit_target(*args):
        manager.navigator.pose = (0.7, 0.25, 0.0)
        return True

    monkeypatch.setattr(manager, '_recovery_local_exit', exit_target)
    assert manager._wait_navigation_with_recovery(2.0, 0.0, 0.0) == TaskResult.SUCCEEDED
    assert spins == [True]
    assert all(goal == (2.0, 0.0, 0.0) for goal, _ in manager.navigator.goals)


def navigator_waits(clock):
    source = Path(__file__).resolve().parents[1] / 'robot_server/robot_navigator.py'
    tree = ast.parse(source.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'BasicNavigator')
    methods = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in {
        'operation_budget', '_operation_remaining', '_wait_for_future', '_wait_for_action_server',
        '_cancel_late_goal', 'isTaskComplete'}]
    scope = {'contextmanager': contextmanager, 'threading': threading,
             'time': SimpleNamespace(monotonic=lambda: clock['now'],
                                     sleep=lambda sec: clock.update(now=clock['now'] + sec))}
    module = ast.fix_missing_locations(ast.Module(body=[ast.ClassDef(
        name='Waits', bases=[], keywords=[], body=methods, decorator_list=[])], type_ignores=[]))
    exec(compile(module, str(source), 'exec'), scope)
    return scope['Waits']()


def test_nested_service_waits_share_parent_deadline_and_restore_it():
    clock = {'now': 100.0}
    navigator = navigator_waits(clock)
    with navigator.operation_budget(100.25):
        with navigator.operation_budget(200.0):
            assert not navigator._wait_for_future(SimpleNamespace(done=lambda: False), timeout_sec=8.0)
        assert clock['now'] == pytest.approx(100.25)
        assert navigator._operation_remaining() == 0.0
    assert math.isinf(navigator._operation_remaining())


def test_navigation_budget_does_not_change_localization_thread_waits():
    navigator = navigator_waits({'now': 100.0})
    result = []
    with navigator.operation_budget(101.0):
        worker = threading.Thread(target=lambda: result.append(navigator._operation_remaining()))
        worker.start()
        worker.join()
        assert navigator._operation_remaining() == 1.0
    assert math.isinf(result[0])


def test_home_http_precheck_consumes_request_budget():
    from flask import Flask, jsonify, request
    clock = {'now': 100.0}
    starts = []

    def precheck(_):
        clock['now'] += 2.0
        return None

    manager = SimpleNamespace(request_replay=lambda *args: None,
                              start_go_home=lambda *args: starts.append(args) or True)
    server = SimpleNamespace(task_manager=manager, _navigation_request_allowed=lambda: True,
                             _depth_required_navigation_error=lambda: None,
                             _localization_required_navigation_error=precheck)
    handler = load_http_server_method('_handle_go_home', request=request, jsonify=jsonify,
        time=SimpleNamespace(monotonic=lambda: clock['now'], time=lambda: 1000.0))
    with Flask(__name__).test_request_context('/go_home', method='POST', json={
            'pose': {'x': 0, 'y': 0}, 'max_duration_sec': 1.0}):
        response, status = handler(server)
        assert status == 409 and response.get_json()['error_code'] == 'RETURN_HOME_TIMEOUT'
    assert not starts


def test_expired_nested_budget_does_not_even_wait_for_action_server():
    navigator = navigator_waits({'now': 100.0})
    navigator.debug = lambda *_: None
    client = SimpleNamespace(wait_for_server=lambda **kw: pytest.fail('过期预算不能启动动作请求'))
    with navigator.operation_budget(99.0):
        assert not navigator._wait_for_action_server(client, 'FollowPath')


def test_late_goal_response_blocks_handoff_until_cancelled_goal_terminates():
    navigator = navigator_waits({'now': 100.0})
    navigator._pending_goal_lock = threading.Lock()
    navigator.result_future = None
    navigator.error = lambda *_: pytest.fail('迟到动作取消不应报错')
    done, canceled = {'value': False}, []
    terminal = SimpleNamespace(done=lambda: done['value'], result=lambda: object())
    handle = SimpleNamespace(accepted=True, cancel_goal_async=lambda: canceled.append(True),
                             get_result_async=lambda: terminal)
    response = SimpleNamespace(result=lambda: handle)
    navigator._pending_goal_responses = [[response, None]]
    assert not navigator.isTaskComplete()
    navigator._cancel_late_goal(response)
    assert canceled == [True]
    assert not navigator.isTaskComplete()
    done['value'] = True
    assert navigator.isTaskComplete()
