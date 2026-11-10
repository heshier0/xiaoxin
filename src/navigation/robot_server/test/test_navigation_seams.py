import ast
from contextlib import contextmanager
from pathlib import Path
import math
import threading
import time
from types import SimpleNamespace

import pytest

from robot_server.navigation_errors import PoseUnavailableError
from test_go_home_docking_strategy import (
    make_manager, TaskResult, recovery_clock, prepare_recovery, load_http_server_method,
)


def navigator():
    path = Path(__file__).resolve().parents[1] / 'robot_server/robot_navigator.py'
    tree = ast.parse(path.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'BasicNavigator')
    cls.bases = []
    scope = {'math': math, 'time': time, 'threading': threading,
             'contextmanager': contextmanager, 'PoseUnavailableError': PoseUnavailableError,
             'TaskResult': SimpleNamespace(UNKNOWN=0),
             'GoalStatus': SimpleNamespace(STATUS_SUCCEEDED=4),
             'rclpy': SimpleNamespace(time=SimpleNamespace(Time=lambda: None),
                                      duration=SimpleNamespace(Duration=lambda **kw: None))}
    exec(compile(ast.Module(body=[cls], type_ignores=[]), str(path), 'exec'), scope)
    node = object.__new__(scope['BasicNavigator'])
    node._pending_goal_lock = threading.Lock()
    node._pending_goal_responses = []
    node._motion_goal_lock = threading.Lock()
    node._motion_tasks = {}
    node.goal_handle = node.result_future = None
    node.error = node.warn = node.debug = node.info = lambda *a: None
    return node


def completed(value):
    return SimpleNamespace(done=lambda: True, result=lambda: value)


def test_pose_lookup_failure_is_explicit_and_map_origin_remains_valid():
    node = navigator()

    def missing(*args, **kw):
        raise RuntimeError('TF unavailable')

    node.tf_buffer = SimpleNamespace(lookup_transform=missing)
    with pytest.raises(PoseUnavailableError):
        node.getCurrentPose()
    transform = SimpleNamespace(transform=SimpleNamespace(
        translation=SimpleNamespace(x=0, y=0), rotation=SimpleNamespace(x=0, y=0, z=0, w=1)))
    node.tf_buffer.lookup_transform = lambda *a, **kw: transform
    assert node.getCurrentPose() == (0, 0, 0)
    transform.transform.translation.x = float('nan')
    with pytest.raises(PoseUnavailableError):
        node.getCurrentPose()


def test_planning_keeps_motion_handle_and_cancel_targets_motion():
    node = navigator()
    canceled = []
    motion_result = SimpleNamespace(done=lambda: False)
    motion = SimpleNamespace(cancel_goal_async=lambda: canceled.append('motion') or completed(None))
    node.goal_handle, node.result_future = motion, motion_result
    node._motion_tasks['NavigateToPose'] = (motion, motion_result)
    planning = SimpleNamespace(accepted=True, get_result_async=lambda: completed(
        SimpleNamespace(status=4, result='path')))
    node._wait_for_action_server = lambda *a, **kw: True
    client = SimpleNamespace(send_goal_async=lambda *a: completed(planning))
    assert node._action_result(client, object(), 'ComputePathToPose', 3) == 'path'
    assert node.goal_handle is motion and node.result_future is motion_result
    node.cancelTask()
    assert canceled == ['motion']


def test_unconfirmed_previous_motion_prevents_new_goal():
    node = navigator()
    result = SimpleNamespace(done=lambda: False)
    node._motion_tasks['NavigateToPose'] = (object(), result)
    sent = []
    client = SimpleNamespace(send_goal_async=lambda *a: sent.append(True))
    with pytest.raises(RuntimeError, match='terminal'):
        node._start_motion(client, object(), 'FollowPath')
    assert not sent


def test_goal_timeout_tracks_and_cancels_its_own_late_response():
    node = navigator()
    callbacks, canceled = [], []
    handle = SimpleNamespace(accepted=True, cancel_goal_async=lambda: canceled.append(True),
                             get_result_async=lambda: completed(SimpleNamespace(status=5)))
    future = SimpleNamespace(done=lambda: False, result=lambda: handle,
                             add_done_callback=lambda cb: callbacks.append(cb))
    node._wait_for_future = lambda *a, **kw: False
    with pytest.raises(TimeoutError):
        node._goal_response(SimpleNamespace(send_goal_async=lambda *a: future), object(), 'Spin')
    assert not node.isTaskComplete()
    callbacks[0](future)
    assert canceled == [True]
    assert node.isTaskComplete()


def test_tf_loss_is_data_failure_not_stall_or_motion_progress(monkeypatch):
    manager = make_manager((0, 0, 0))
    recovery_clock(monkeypatch)
    monkeypatch.setattr(manager, '_recovery_health', lambda: (True, ''))

    def missing():
        raise PoseUnavailableError('TF lost')

    manager.navigator.getCurrentPose = missing
    assert manager._wait_navigation_attempt(None) == (TaskResult.FAILED, 'data_unavailable')
    assert manager.navigator.goals == []


def test_no_local_exit_or_clear_while_pose_missing(monkeypatch):
    manager = make_manager((0, 0, 0))
    prepare_recovery(manager, monkeypatch)

    def missing():
        raise PoseUnavailableError('TF lost')

    manager.navigator.getCurrentPose = missing
    manager._recovery_local_exit = lambda *a: pytest.fail('must not choose local exit')
    manager.navigator.clearAllCostmaps = lambda: pytest.fail('must not clear map')
    assert manager._run_navigation_recovery(
        2, 0, 0, TaskResult.FAILED, 'data_unavailable', 105, None) == TaskResult.FAILED
    assert not manager.navigator.goals


def test_control_owner_preserves_undock_and_finalize_but_expires_stale_commands():
    messages = []
    manager = SimpleNamespace(_velocity_owner='alignment', _velocity_owner_time=10,
                              active=threading.Event(), _cancel_requested=threading.Event())
    server = SimpleNamespace(task_manager=manager,
                             velocity_owner_pub=SimpleNamespace(publish=lambda m: messages.append(m.data)))
    now = {'value': 10.1}
    publish = load_http_server_method('_publish_velocity_owner', String=SimpleNamespace,
        time=SimpleNamespace(monotonic=lambda: now['value']))
    # 离桩和终点精修的直接控制不要求 Nav2 的跟踪动作仍在运行。
    publish(server)
    assert messages[-1] == 'alignment'
    now['value'] = 11
    publish(server)
    assert messages[-1] == 'idle'
    manager._velocity_owner = 'controller'
    manager.active.set()
    publish(server)
    assert messages[-1] == 'controller'
    manager._cancel_requested.set()
    publish(server)
    assert messages[-1] == 'idle'
