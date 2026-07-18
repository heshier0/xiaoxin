import ast
import json
import math
import os
from pathlib import Path
import threading
import time
import types


HTTP_SERVER = (
    Path(__file__).resolve().parents[1] / 'robot_server' / 'http_server.py'
)
NAVIGATION_CONFIG = 'm10p_2d_localization.lua'
CARTOGRAPHER_NODE = (
    Path(__file__).resolve().parents[2] / 'localization' / 'cartographer_ros' /
    'cartographer_ros' / 'cartographer_ros' / 'node.cc'
)
CARTOGRAPHER_MAIN = CARTOGRAPHER_NODE.with_name('node_main.cc')
ROBOT_NAVIGATOR = HTTP_SERVER.with_name('robot_navigator.py')


class FakeLogger:
    def debug(self, *_args):
        pass

    def info(self, *_args):
        pass

    def warning(self, *_args):
        pass

    def error(self, *_args):
        pass


def _load_method(name):
    tree = ast.parse(HTTP_SERVER.read_text(encoding='utf-8'))
    server_class = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef)
        and node.name == 'NavigationServer'
    )
    method = next(
        node for node in server_class.body
        if isinstance(node, ast.FunctionDef) and node.name == name
    )
    namespace = {
        'NAVIGATION_LOCALIZATION_CONFIG': NAVIGATION_CONFIG,
        'BOOT_INITIAL_POSE_SUB_TIMEOUT_SEC': 1.0,
        'LOCALIZATION_SWITCH_SETTLE_SEC': 0.0,
        'STARTUP_RELOCALIZATION_PROBE_MAX_ATTEMPTS': 3,
        'STARTUP_RELOCALIZATION_PROBE_RETRY_COOLDOWN_SEC': 5.0,
        'STARTUP_RELOCALIZATION_PROBE_TIMEOUT_SEC': 1.0,
        'logger': FakeLogger(),
        'math': math,
        'os': os,
        'time': time,
    }
    exec(compile(ast.Module(body=[method], type_ignores=[]),
                 str(HTTP_SERVER), 'exec'), namespace)
    return namespace[name]


class FakeNavigator:
    def __init__(self):
        self.pose = (1.0, 2.0, 0.3)
        self.requests = []
        self.next_request_id = 9001
        self.initialpose_subscribers = 1

    def count_subscribers(self, _topic):
        return self.initialpose_subscribers

    def getCurrentPose(self):
        return self.pose

    def setInitialPoseByPoint(self, *pose):
        self.requests.append(pose)
        return self.next_request_id


class FakeNavigationManager:
    def __init__(self):
        self.switches = []

    def switch_localization_config(self, config):
        self.switches.append(config)
        return True


class FakeServer:
    def __init__(self):
        self._navigation_localization_ready = threading.Event()
        self._localization_switching = threading.Event()
        self._localization_generation = 7
        self._localization_generation_lock = threading.Lock()
        self._pose_restore_done = threading.Event()
        self._pose_restore_done.set()
        self._pose_trusted = threading.Event()
        self._pose_trusted.set()
        self._pose_save_enabled = threading.Event()
        self._pose_save_enabled.set()
        self._manual_relocalization_required = False
        self._startup_relocalization_generation = 7
        self._startup_relocalization_started_monotonic = 10.0
        self._startup_relocalization_request_id = 101
        self._startup_relocalization_expected_pose = (1.0, 2.0, 0.3)
        self._startup_relocalization_probe_attempts = 1
        self._startup_relocalization_retry_after_monotonic = 0.0
        self._startup_relocalization_probe_exhausted_logged = False
        self._startup_relocalization_rejection_logged_id = None
        self._relocalization_condition = threading.Condition()
        self._latest_relocalization_trajectory_id = 3
        requested_pose = {'x': 1.0, 'y': 2.0, 'yaw': 0.3}
        self._last_relocalization_started = {
            'trajectory_id': 3,
            'request_id': 101,
            '_received_monotonic': 10.5,
            'requested_pose': requested_pose.copy(),
        }
        self._last_relocalization_status = {
            'trajectory_id': 3,
            'request_id': 101,
            '_received_monotonic': 11.0,
            'accepted': True,
            'matched': True,
            'reason': 'accepted',
            'score': 0.68,
            'origin_score': 0.3,
            'correction_distance': 0.25,
            'correction_yaw': 0.02,
            'requested_pose': requested_pose.copy(),
        }
        self.mode = 'navigation_local_initializing'
        self.config = NAVIGATION_CONFIG
        self.health = (True, '')
        self.trusted_reason = None
        self.dock_recovery_calls = 0
        self.navigator = FakeNavigator()
        self._last_pose_health_sample = object()
        self.post_goal_self_localization_min_score = 0.62
        self.post_goal_self_localization_timeout = 1.0
        self.post_goal_self_localization_nontrivial_min_score = 0.65
        self.post_goal_self_localization_min_score_improvement = 0.03
        self.seeded_relocalization_min_origin_score = 0.50
        self.post_goal_self_localization_max_correction_distance = 0.50
        self.post_goal_self_localization_max_correction_yaw = 0.30
        self.manual_relocalization_updates = []

    def _get_localization_status(self):
        return {
            'mode': self.mode,
            'config': self.config,
            'switching': self._localization_switching.is_set(),
            'navigation_ready': self._navigation_localization_ready.is_set(),
        }

    def _check_pose_health(self):
        return self.health

    def _current_localization_generation(self):
        return self._localization_generation

    def _normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    def _scan_relocalization_status_ok(self, status):
        return status.get('accepted') is True

    def _relocalization_status_matches_pose(self, status, expected_pose):
        requested = status.get('requested_pose', {})
        return (
            requested.get('x'), requested.get('y'), requested.get('yaw')
        ) == expected_pose

    def _set_localization_mode(self, mode, config):
        self.mode = mode
        self.config = config

    def _set_manual_relocalization_required(self, required, reason):
        self._manual_relocalization_required = bool(required)
        self.manual_relocalization_updates.append((bool(required), reason))

    def _mark_pose_trusted(self, reason):
        self._pose_trusted.set()
        self.trusted_reason = reason

    def _maybe_trigger_dock_startup_recovery(self, _context):
        self.dock_recovery_calls += 1


def _bind_recover(server):
    probe = _load_method('_start_startup_relocalization_probe')
    server._start_startup_relocalization_probe = types.MethodType(
        probe, server)
    commit = _load_method('_commit_navigation_localization_ready')
    server._commit_navigation_localization_ready = types.MethodType(
        commit, server)
    current_pose_ok = _load_method(
        '_scan_relocalization_current_pose_ok')
    server._scan_relocalization_current_pose_ok = types.MethodType(
        current_pose_ok, server)
    method = _load_method('_try_recover_startup_localization_ready')
    server._try_recover_startup_localization_ready = types.MethodType(
        method, server)


def _recover(server, context='test'):
    _bind_recover(server)
    return server._try_recover_startup_localization_ready(context)


def test_healthy_startup_pose_recovers_navigation_ready():
    server = FakeServer()

    assert _recover(server)
    assert server._navigation_localization_ready.is_set()
    assert server.mode == 'navigation_local'
    assert server.trusted_reason == 'startup localization recovered after test'


def test_startup_accepts_an_already_aligned_current_scan():
    server = FakeServer()
    server._last_relocalization_status['accepted'] = False
    server._last_relocalization_status['reason'] = 'safety_gate'
    server._last_relocalization_status['score'] = 0.673
    server._last_relocalization_status['origin_score'] = 0.655

    assert _recover(server, 'aligned startup scan')
    assert server._navigation_localization_ready.is_set()

    ambiguous = FakeServer()
    ambiguous._last_relocalization_status['accepted'] = False
    ambiguous._last_relocalization_status['reason'] = 'safety_gate'
    ambiguous._last_relocalization_status['score'] = 0.673
    ambiguous._last_relocalization_status['origin_score'] = 0.655
    ambiguous._last_relocalization_status['correction_distance'] = 0.8
    assert not _recover(ambiguous, 'ambiguous startup scan')

    low_score = FakeServer()
    low_score._last_relocalization_status['accepted'] = False
    low_score._last_relocalization_status['reason'] = 'safety_gate'
    low_score._last_relocalization_status['score'] = 0.649
    low_score._last_relocalization_status['origin_score'] = 0.64
    assert not _recover(low_score, 'low-score startup scan')


def test_saved_or_manual_seed_uses_its_origin_scan_score():
    server = FakeServer()
    seed_ok = types.MethodType(
        _load_method('_scan_relocalization_seed_pose_ok'), server)

    assert seed_ok({'origin_score': 0.548})
    assert not seed_ok({'origin_score': 0.0})
    assert not seed_ok({'origin_score': 0.499})
    assert not seed_ok({'origin_score': float('nan')})
    assert not seed_ok({})


def test_manual_seed_commits_and_saves_only_after_scan_validation():
    def prepare(origin_score):
        server = FakeServer()
        events = []
        status = {
            'accepted': False,
            'origin_score': origin_score,
        }
        server._wait_initialpose_subscriber = lambda timeout_sec: True
        server._wait_static_map_received = lambda timeout_sec: True
        server._publish_initial_pose_and_wait_status = (
            lambda *_args: (status, 12))
        server._scan_relocalization_seed_pose_ok = types.MethodType(
            _load_method('_scan_relocalization_seed_pose_ok'), server)
        server._matched_pose_from_status = lambda _status: None
        server._wait_stable_relocalized_pose = (
            lambda expected, *_args, **_kwargs: expected)
        server._commit_navigation_localization_ready = (
            lambda *_args, **_kwargs: (
                events.append('commit') or
                server._navigation_localization_ready.set() or True))
        def save_pose(*_args, **_kwargs):
            assert not server._localization_switching.is_set()
            events.append('save')
            return True

        server._save_pose_to_file = save_pose
        prepare_retry = _load_method(
            '_prepare_startup_relocalization_retry')
        server._prepare_startup_relocalization_retry = types.MethodType(
            prepare_retry, server)
        server._mark_pose_untrusted = (
            lambda _reason: events.append('untrusted'))
        apply_pose = types.MethodType(
            _load_method('_apply_manual_initial_pose_locked'), server)
        return server, events, apply_pose

    accepted, accepted_events, apply_accepted = prepare(0.548)
    apply_accepted(1.0, 2.0, 0.3, 7)
    assert accepted._navigation_localization_ready.is_set()
    assert accepted_events == ['commit', 'save']

    rejected, rejected_events, apply_rejected = prepare(0.499)
    apply_rejected(1.0, 2.0, 0.3, 7)
    assert not rejected._navigation_localization_ready.is_set()
    assert rejected.mode == 'navigation_local_initializing'
    assert rejected_events == ['untrusted']

    unstable, unstable_events, apply_unstable = prepare(0.548)
    unstable._wait_stable_relocalized_pose = (
        lambda *_args, **_kwargs: None)
    apply_unstable(1.0, 2.0, 0.3, 7)
    assert not unstable._navigation_localization_ready.is_set()
    assert unstable.mode == 'navigation_local_initializing'
    assert unstable._startup_relocalization_generation == 7
    assert unstable._pose_restore_done.is_set()
    assert unstable_events == ['untrusted']


def test_recheck_preserves_localization_safety_guards():
    server = FakeServer()
    server.health = (False, 'TF stale')
    assert not _recover(server)

    server = FakeServer()
    server._manual_relocalization_required = True
    assert not _recover(server)

    server = FakeServer()
    server._pose_restore_done.clear()
    assert not _recover(server)

    server = FakeServer()
    server.mode = 'switching_to_navigation_local'
    assert not _recover(server)

    server = FakeServer()
    server._navigation_localization_ready.set()
    server._localization_switching.set()
    assert not _recover(server)

    server = FakeServer()
    server.config = 'mapping.lua'
    assert not _recover(server)

    server = FakeServer()
    server._last_relocalization_status['_received_monotonic'] = 9.0
    assert not _recover(server)

    server = FakeServer()
    server._last_relocalization_started['_received_monotonic'] = 9.0
    assert not _recover(server)

    server = FakeServer()
    server._last_relocalization_status['requested_pose']['x'] = 9.0
    assert not _recover(server)

    server = FakeServer()
    server._last_relocalization_status['accepted'] = False
    assert not _recover(server)
    assert server._startup_relocalization_request_id is None
    assert server._startup_relocalization_retry_after_monotonic > 0.0
    assert server.navigator.requests == []

    server = FakeServer()
    server._last_relocalization_status['request_id'] = 100
    assert not _recover(server)

    server = FakeServer()
    server._last_relocalization_started['request_id'] = 100
    server._last_relocalization_status['request_id'] = 100
    assert not _recover(server)

    server = FakeServer()
    delayed_pose = {'x': 8.0, 'y': 9.0, 'yaw': 1.2}
    server._last_relocalization_started['requested_pose'] = delayed_pose.copy()
    server._last_relocalization_status['requested_pose'] = delayed_pose.copy()
    assert not _recover(server)


def test_missing_startup_evidence_requests_a_bound_scan_probe():
    server = FakeServer()
    server._startup_relocalization_request_id = None
    server._startup_relocalization_expected_pose = None

    assert not _recover(server, 'map editor opened')
    assert server.navigator.requests == [(1.0, 2.0, 0.3)]
    assert server._startup_relocalization_request_id == 9001
    assert server._startup_relocalization_expected_pose == (1.0, 2.0, 0.3)
    assert server._startup_relocalization_started_monotonic is not None

    unavailable = FakeServer()
    unavailable._startup_relocalization_request_id = None
    unavailable._startup_relocalization_expected_pose = None
    unavailable.navigator.initialpose_subscribers = 0
    assert not _recover(unavailable, 'subscriber unavailable')
    assert unavailable.navigator.requests == []
    assert unavailable._startup_relocalization_request_id is None


def test_missing_probe_result_retries_with_a_limit():
    server = FakeServer()
    server._last_relocalization_started = None
    server._last_relocalization_status = None
    server._startup_relocalization_started_monotonic = time.monotonic() - 2.0

    assert not _recover(server, 'dropped result')
    assert server.navigator.requests == [(1.0, 2.0, 0.3)]
    assert server._startup_relocalization_request_id == 9001
    assert server._startup_relocalization_probe_attempts == 2

    exhausted = FakeServer()
    exhausted._last_relocalization_started = None
    exhausted._last_relocalization_status = None
    exhausted._startup_relocalization_started_monotonic = (
        time.monotonic() - 2.0)
    exhausted._startup_relocalization_probe_attempts = 3

    assert not _recover(exhausted, 'retry exhausted')
    assert exhausted.navigator.requests == []
    assert exhausted._startup_relocalization_request_id is None
    assert exhausted._startup_relocalization_probe_exhausted_logged

    exhausted._startup_relocalization_retry_after_monotonic = (
        time.monotonic() - 1.0)
    assert not _recover(exhausted, 'retry cooldown elapsed')
    assert exhausted.navigator.requests == [(1.0, 2.0, 0.3)]
    assert exhausted._startup_relocalization_probe_attempts == 1


def test_rejected_probe_retries_once_cooldown_expires():
    server = FakeServer()
    server._last_relocalization_status.update({
        'matched': False,
        'accepted': False,
        'reason': 'no_match',
    })

    assert not _recover(server, 'rejected scan')
    assert server.navigator.requests == []
    assert server._startup_relocalization_request_id is None

    server._startup_relocalization_retry_after_monotonic = (
        time.monotonic() - 1.0)
    assert not _recover(server, 'rejection cooldown elapsed')
    assert server.navigator.requests == [(1.0, 2.0, 0.3)]
    assert server._startup_relocalization_probe_attempts == 2

    max_attempts = FakeServer()
    max_attempts._startup_relocalization_probe_attempts = 3
    max_attempts._last_relocalization_status.update({
        'matched': False,
        'accepted': False,
        'reason': 'no_match',
    })
    assert not _recover(max_attempts, 'third rejected scan')
    max_attempts._startup_relocalization_retry_after_monotonic = (
        time.monotonic() - 1.0)
    assert not _recover(max_attempts, 'max-attempt cooldown elapsed')
    assert max_attempts.navigator.requests == [(1.0, 2.0, 0.3)]
    assert max_attempts._startup_relocalization_probe_attempts == 1


def test_timeout_recheck_keeps_result_that_arrives_during_commit():
    server = FakeServer()
    server._last_relocalization_started = None
    server._last_relocalization_status = None
    server._startup_relocalization_started_monotonic = time.monotonic() - 2.0

    class InjectResultOnSecondSnapshot:
        def __init__(self):
            self.snapshots = 0

        def __enter__(self):
            self.snapshots += 1
            if self.snapshots == 2:
                received = time.monotonic() - 0.5
                requested = {'x': 1.0, 'y': 2.0, 'yaw': 0.3}
                server._last_relocalization_started = {
                    'trajectory_id': 3,
                    'request_id': 101,
                    '_received_monotonic': received,
                    'requested_pose': requested.copy(),
                }
                server._last_relocalization_status = {
                    'trajectory_id': 3,
                    'request_id': 101,
                    '_received_monotonic': received + 0.1,
                    'accepted': True,
                    'requested_pose': requested.copy(),
                }
            return self

        def __exit__(self, *_args):
            return False

    server._relocalization_condition = InjectResultOnSecondSnapshot()

    assert _recover(server, 'timeout race')
    assert server._navigation_localization_ready.is_set()
    assert server.navigator.requests == []


def test_transition_clears_old_localization_evidence():
    server = FakeServer()
    server._navigation_localization_ready.set()
    server._localization_switching.set()
    bump = _load_method('_bump_localization_generation')
    server._bump_localization_generation = types.MethodType(bump, server)
    begin = types.MethodType(
        _load_method('_begin_localization_transition'), server)

    generation = begin('mapping', 'mapping')

    assert generation == 8
    assert not server._navigation_localization_ready.is_set()
    assert not server._pose_trusted.is_set()
    assert not server._pose_save_enabled.is_set()
    assert not server._pose_restore_done.is_set()
    assert not server._localization_switching.is_set()
    assert server._startup_relocalization_generation is None
    assert server._startup_relocalization_request_id is None
    assert server._startup_relocalization_expected_pose is None
    assert server._startup_relocalization_probe_attempts == 0
    assert server._startup_relocalization_retry_after_monotonic == 0.0
    assert not server._startup_relocalization_probe_exhausted_logged
    assert server._startup_relocalization_rejection_logged_id is None
    assert server._last_relocalization_started is None
    assert server._last_relocalization_status is None
    assert server._latest_relocalization_trajectory_id == -1


def test_pose_persistence_rejects_unready_and_stale_generations(tmp_path):
    server = FakeServer()
    server._pose_file_lock = threading.Lock()
    server._current_map_metadata = lambda: {
        'map_file': '/maps/myfloor3',
        'map_name': 'myfloor3',
        'pbstream_size': 123,
        'pbstream_mtime_ns': 456,
    }
    save = _load_method('_save_pose_to_file')
    pose_file = tmp_path / 'last_known_pose.json'
    save.__globals__.update({
        'POSE_PERSISTENCE_ENABLED': True,
        'POSE_SAVE_FILE': str(pose_file),
    })
    save = types.MethodType(save, server)

    server._navigation_localization_ready.clear()
    assert not save(1.0, 2.0, 0.3, 'unready', generation=7)
    assert not pose_file.exists()

    server._navigation_localization_ready.set()
    assert not save(1.0, 2.0, 0.3, 'stale', generation=6)
    assert not pose_file.exists()

    assert save(1.0, 2.0, 0.3, 'validated', generation=7)
    saved = json.loads(pose_file.read_text(encoding='utf-8'))
    assert saved['source'] == 'validated'
    assert saved['map_name'] == 'myfloor3'
    assert not (tmp_path / 'last_known_pose.json.tmp').exists()

    server._localization_switching.set()
    assert not save(9.0, 9.0, 0.0, 'switching', generation=7)
    assert json.loads(pose_file.read_text(encoding='utf-8')) == saved


def test_navigation_config_switch_requires_fresh_scan_and_stable_pose():
    def prepare(origin_score, stable=True, bump_generation=False):
        server = FakeServer()
        server.mode = 'startup_global'
        server.config = 'startup_localization.lua'
        server._navigation_localization_ready.clear()
        server._pose_trusted.clear()
        server._pose_save_enabled.clear()
        server.navigation_manager = FakeNavigationManager()
        server._wait_initialpose_subscriber = lambda _timeout: True
        server._wait_static_map_received = lambda _timeout: True
        server._publish_initial_pose_and_wait_status = lambda *_args: ({
            'accepted': False,
            'origin_score': origin_score,
        }, 12)
        server._scan_relocalization_seed_pose_ok = types.MethodType(
            _load_method('_scan_relocalization_seed_pose_ok'), server)
        server._matched_pose_from_status = lambda _status: None

        def wait_stable(expected, *_args, **_kwargs):
            if bump_generation:
                server._localization_generation += 1
            return expected if stable else None

        server._wait_stable_relocalized_pose = wait_stable
        server._prepare_startup_relocalization_retry = types.MethodType(
            _load_method('_prepare_startup_relocalization_retry'), server)
        server._mark_pose_untrusted = types.MethodType(
            _load_method('_mark_pose_untrusted'), server)
        server._commit_navigation_localization_ready = types.MethodType(
            _load_method('_commit_navigation_localization_ready'), server)
        switch = _load_method(
            '_switch_to_navigation_localization_if_needed_locked')
        switch.__globals__.update({
            'AUTO_SWITCH_TO_NAVIGATION_LOCALIZATION': True,
            'STARTUP_LOCALIZATION_CONFIG': 'startup_localization.lua',
            'LOCALIZATION_SWITCH_READY_TIMEOUT_SEC': 1.0,
        })
        return server, types.MethodType(switch, server)

    accepted, switch_accepted = prepare(0.548)
    assert switch_accepted('test', 7, (1.0, 2.0, 0.3))
    assert accepted._navigation_localization_ready.is_set()
    assert accepted._pose_trusted.is_set()
    assert accepted.navigation_manager.switches == [NAVIGATION_CONFIG]

    rejected, switch_rejected = prepare(0.499)
    assert not switch_rejected('test', 7, (1.0, 2.0, 0.3))
    assert not rejected._navigation_localization_ready.is_set()
    assert not rejected._pose_trusted.is_set()
    assert rejected.mode == 'navigation_local_initializing'
    assert rejected._startup_relocalization_generation == 7

    unstable, switch_unstable = prepare(0.548, stable=False)
    assert not switch_unstable('test', 7, (1.0, 2.0, 0.3))
    assert not unstable._navigation_localization_ready.is_set()
    assert unstable.mode == 'navigation_local_initializing'

    stale, switch_stale = prepare(0.548, bump_generation=True)
    assert not switch_stale('test', 7, (1.0, 2.0, 0.3))
    assert not stale._navigation_localization_ready.is_set()
    assert not stale._pose_trusted.is_set()


def test_ready_commit_is_generation_atomic_and_honors_manual_lock():
    server = FakeServer()
    commit = types.MethodType(
        _load_method('_commit_navigation_localization_ready'), server)

    assert not commit(6, 'stale')
    assert not server._navigation_localization_ready.is_set()

    server._manual_relocalization_required = True
    assert not commit(7, 'blocked')
    assert commit(7, 'manual recovery', allow_manual_required=True)
    assert server._navigation_localization_ready.is_set()
    assert server.mode == 'navigation_local'
    assert server.trusted_reason == 'manual recovery'


def test_navigation_precheck_and_map_poll_trigger_recheck():
    server = FakeServer()
    enforce = _load_method('_enforce_pose_health_or_lock')
    _bind_recover(server)

    assert types.MethodType(enforce, server)('navigate test')
    assert server.dock_recovery_calls == 0

    blocked = FakeServer()
    blocked.health = (False, 'TF stale')
    _bind_recover(blocked)
    assert not types.MethodType(enforce, blocked)('navigate test')
    assert blocked.dock_recovery_calls == 1

    stale_lock = FakeServer()
    stale_lock.mode = 'navigation_local'
    stale_lock._navigation_localization_ready.set()
    stale_lock._manual_relocalization_required = True
    _bind_recover(stale_lock)
    assert types.MethodType(enforce, stale_lock)('single nav')
    assert not stale_lock._manual_relocalization_required
    assert stale_lock.manual_relocalization_updates[-1][0] is False

    unhealthy_lock = FakeServer()
    unhealthy_lock.mode = 'navigation_local'
    unhealthy_lock._navigation_localization_ready.set()
    unhealthy_lock._manual_relocalization_required = True
    unhealthy_lock.health = (False, 'TF stale')
    _bind_recover(unhealthy_lock)
    assert not types.MethodType(enforce, unhealthy_lock)('queue nav')
    assert unhealthy_lock._manual_relocalization_required

    text = HTTP_SERVER.read_text(encoding='utf-8')
    current_pose = text.split(
        'def _handle_get_current_pose', 1)[1].split(
            'def _handle_get_current_scan', 1)[0]
    change_map = text.split(
        'def _handle_change_map', 1)[1].split(
            'def set_nav_handle', 1)[0]
    mapping = text.split(
        'def _handle_start_mapping', 1)[1].split(
            'def _handle_save_map', 1)[0]
    set_initial_pose = text.split(
        'def _handle_set_initial_pose', 1)[1].split(
            'def _handle_get_nav_state', 1)[0]
    restore = text.split(
        'def _restore_initial_pose_when_ready_locked', 1)[1].split(
            'def _wait_startup_global_localization_ready', 1)[0]
    result_callback = text.split(
        'def _relocalization_status_callback', 1)[1].split(
            'def _depth_status_callback', 1)[0]

    assert '_try_recover_startup_localization_ready(' in current_pose
    assert '"current_pose poll"' in current_pose
    assert '_try_recover_startup_localization_ready(' in restore
    assert '"startup pose restore completed"' in restore
    assert '_try_recover_startup_localization_ready(' in result_callback
    assert '"Cartographer relocalization result"' in result_callback
    assert '_begin_localization_transition(' in change_map
    assert mapping.count('_begin_localization_transition(') == 2
    assert '_begin_localization_transition(' in set_initial_pose
    assert '_localization_switching.set()' not in set_initial_pose


def test_failed_post_goal_rollback_does_not_block_next_single_or_queue():
    server = FakeServer()
    server.mode = 'navigation_local'
    server._navigation_localization_ready.set()
    server._manual_relocalization_required = True
    server._relocalization_transaction_is_current = lambda *_args: True
    server._publish_initial_pose_and_wait_status = lambda *_args: (None, None)
    server._mark_pose_untrusted = lambda reason: setattr(
        server, 'untrusted_reason', reason)

    rollback = types.MethodType(
        _load_method('_rollback_post_goal_relocalization'), server)
    assert not rollback((1.0, 2.0, 0.3), 'post-goal test', 7, 12)
    assert not server._manual_relocalization_required

    enforce = types.MethodType(
        _load_method('_enforce_pose_health_or_lock'), server)
    assert enforce('navigate_to_pose precheck')
    assert enforce('follow_waypoints precheck')


def test_cartographer_status_echoes_initial_pose_request_id():
    node = CARTOGRAPHER_NODE.read_text(encoding='utf-8')
    node_main = CARTOGRAPHER_MAIN.read_text(encoding='utf-8')
    navigator = ROBOT_NAVIGATOR.read_text(encoding='utf-8')

    assert node.count('<< ",\\\"request_id\\\":" << request_id') == 2
    assert 'msg->header.stamp.sec' in node_main
    assert 'msg->header.stamp.nanosec' in node_main
    assert 'trajectory_id, requested_pose, request_id' in node_main
    assert 'int(pose.header.stamp.sec) * 1_000_000_000' in navigator
