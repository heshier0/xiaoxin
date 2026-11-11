import threading
from types import SimpleNamespace

import pytest

from test_go_home_docking_strategy import (
    make_manager, prepare_recovery, make_full_scan, TaskResult, load_http_server_method,
)


def setup_retrace(monkeypatch):
    manager = make_manager((0.4, 0, 0))
    prepare_recovery(manager, monkeypatch)
    module = __import__(manager.__module__, fromlist=['time'])
    manager.server._odom_lock = threading.Lock()
    manager.server._retrace_trail = SimpleNamespace(corridor=lambda now: ((0.4, 0, 0), 0.25))
    manager.server._last_scan = make_full_scan()
    pose = [0.4, 0.0, 0.0]
    commands = []
    manager._get_latest_odom_pose = lambda **kw: tuple(pose)

    def publish(v=0.0, w=0.0, velocity_owner='alignment'):
        commands.append((v, w, velocity_owner))
        pose[0] += v * 0.1
        pose[2] += w * 0.1

    manager._publish_direct_cmd = publish
    return manager, module, commands, pose


def test_retrace_stops_between_backup_turn_and_replan(monkeypatch):
    manager, module, commands, pose = setup_retrace(monkeypatch)
    assert manager._recovery_retrace(2, 1, module.time.monotonic() + 30)
    reverse = [i for i, cmd in enumerate(commands) if cmd[0] < 0]
    turns = [i for i, cmd in enumerate(commands) if cmd[1] != 0]
    assert reverse and turns
    assert all(commands[i] == (-0.05, 0, 'escape') for i in reverse)
    assert turns[0] > reverse[-1] + 3
    assert all(cmd[:2] == (0, 0) for cmd in commands[reverse[-1] + 1:turns[0]])
    assert 0.22 <= 0.4 - pose[0] <= 0.25
    assert commands[-1][:2] == (0, 0)
    assert manager.recovery_snapshot()['state'] == 'retrace_replan'


@pytest.mark.parametrize('reason', ['docking', 'history', 'budget', 'cancel', 'handoff'])
def test_retrace_refuses_invalid_entry_without_motion(monkeypatch, reason):
    manager, module, commands, _ = setup_retrace(monkeypatch)
    deadline = module.time.monotonic() + 30
    if reason == 'docking':
        manager.server._docking_collision_bypass_active = True
    elif reason == 'history':
        manager.server._retrace_trail.corridor = lambda now: None
    elif reason == 'budget':
        deadline = module.time.monotonic() + 5
    elif reason == 'cancel':
        manager._cancel_requested.set()
    elif reason == 'handoff':
        manager._cancel_queue_nav_and_wait = lambda *a, **k: False
        with pytest.raises(TimeoutError):
            manager._recovery_retrace(2, 1, deadline)
        assert commands == []
        return
    assert not manager._recovery_retrace(2, 1, deadline)
    assert commands == []


@pytest.mark.parametrize('reason', ['cancel', 'deviation', 'health', 'no_progress'])
def test_interrupted_backup_stops_and_never_starts_turn(monkeypatch, reason):
    manager, module, commands, pose = setup_retrace(monkeypatch)
    publish = manager._publish_direct_cmd

    def interrupt(v=0, w=0, **kwargs):
        publish(v, w, **kwargs)
        if v < 0:
            if reason == 'cancel':
                manager._cancel_requested.set()
            elif reason == 'deviation':
                pose[1] = 0.1
            elif reason == 'health':
                manager._recovery_health = lambda: (False, 'lost')
            else:
                pose[0] = 0.4

    manager._publish_direct_cmd = interrupt
    assert not manager._recovery_retrace(2, 1, module.time.monotonic() + 30)
    assert commands[-1][:2] == (0, 0)
    assert not any(w for _, w, _ in commands)


def test_failed_stop_confirmation_prevents_turn_or_handoff(monkeypatch):
    manager, module, commands, _ = setup_retrace(monkeypatch)
    manager._wait_retrace_stop = lambda deadline: False
    with pytest.raises(TimeoutError):
        manager._recovery_retrace(2, 1, module.time.monotonic() + 30)
    assert not any(w for _, w, _ in commands)


def test_shared_recovery_attempts_retrace_once_then_replans_original_target(monkeypatch):
    manager = make_manager((0, 0, 0))
    prepare_recovery(manager, monkeypatch)
    results = iter([(TaskResult.FAILED, 'motion_blocked'),
                    (TaskResult.FAILED, 'motion_blocked'),
                    (TaskResult.SUCCEEDED, 'nav2_result')])
    manager._wait_navigation_attempt = lambda _: next(results)
    manager._queue_target_has_path = lambda *a: True
    attempts = []
    manager._recovery_retrace = lambda x, y, deadline: attempts.append((x, y)) or True
    assert manager._wait_navigation_with_recovery(2, 1, 0) == TaskResult.SUCCEEDED
    assert attempts == [(2, 1)]
    assert len(manager.navigator.goals) == 2


def test_escape_owner_expires_and_docking_keeps_its_own_authority(monkeypatch):
    import time
    manager = make_manager((0, 0, 0))
    manager.active.set()
    manager._velocity_owner = 'escape'
    manager._velocity_owner_time = time.monotonic()
    owners = []
    server = SimpleNamespace(task_manager=manager,
        velocity_owner_pub=SimpleNamespace(publish=lambda msg: owners.append(msg.data)),
        _docking_collision_bypass_active=False)
    publish = load_http_server_method('_publish_velocity_owner', String=SimpleNamespace)
    publish(server)
    assert owners[-1] == 'escape'
    manager._velocity_owner_time -= 1
    publish(server)
    assert owners[-1] == 'idle'
    server._docking_collision_bypass_active = True
    publish(server)
    assert owners[-1] == 'docking'
