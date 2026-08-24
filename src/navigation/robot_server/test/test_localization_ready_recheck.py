import ast
import math
import os
from pathlib import Path
import threading
import time
import types

import pytest


HTTP_SERVER = (
    Path(__file__).resolve().parents[1] / 'robot_server' / 'http_server.py'
)
NAVIGATION_CONFIG = 'm10p_2d_localization.lua'
CARTOGRAPHER_NODE = (
    Path(__file__).resolve().parents[2] / 'localization' / 'cartographer_ros' /
    'cartographer_ros' / 'cartographer_ros' / 'node.cc'
)
CARTOGRAPHER_MAIN = CARTOGRAPHER_NODE.with_name('node_main.cc')
LOCALIZATION_LAUNCH = (
    Path(__file__).resolve().parents[2] / 'slam_control' / 'launch' /
    'localization.launch.py'
)
POSE_GRAPH_2D = (
    Path(__file__).resolve().parents[2] / 'localization' / 'cartographer' /
    'cartographer' / 'mapping' / 'internal' / '2d' / 'pose_graph_2d.cc'
)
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

    def exception(self, *_args):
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
        'BOOT_INITIAL_POSE_SETTLE_SEC': 0.0,
        'LOCALIZATION_SWITCH_SETTLE_SEC': 0.0,
        'STARTUP_RELOCALIZATION_PROBE_TIMEOUT_SEC': 12.0,
        'STARTUP_LOCALIZATION_CONFIG': NAVIGATION_CONFIG,
        'logger': FakeLogger(),
        'math': math,
        'os': os,
        'threading': threading,
        'time': time,
    }
    exec(compile(ast.Module(body=[method], type_ignores=[]),
                 str(HTTP_SERVER), 'exec'), namespace)
    return namespace[name]


def test_startup_pose_always_uses_calibrated_dock_pose():
    text = HTTP_SERVER.read_text(encoding='utf-8')
    assert 'ROBOT_STARTUP_DOCK_REVERSE_YAW' not in text
    assert 'ROBOT_STARTUP_DOCK_FORWARD_OFFSET' not in text
    assert 'ROBOT_STARTUP_DOCK_LATERAL_OFFSET' not in text
    assert 'last_known_pose' not in text
    assert 'AUTO_RESTORE_DOCK_POSE_WHEN_CHARGING' not in text
    assert '_maybe_trigger_dock_startup_recovery' not in text

    server = types.SimpleNamespace()
    server._normalize_angle = lambda angle: math.atan2(
        math.sin(angle), math.cos(angle))
    server._load_home_pose_from_current_map = lambda: {
        'x': 0.2495,
        'y': 0.0835,
        'theta': math.pi,
        'source': 'home_tag_0',
    }
    server._dock_startup_pose_from_home_pose = types.MethodType(
        _load_method('_dock_startup_pose_from_home_pose'), server)

    pose = types.MethodType(_load_method('_resolve_startup_pose'), server)()

    assert pose['source'] == 'dock_pose_from_home_tag_0'
    assert pose['x'] == pytest.approx(0.2495)
    assert pose['y'] == pytest.approx(0.0835)
    assert pose['theta'] == pytest.approx(0.0)


def test_localization_waits_for_authoritative_pose_before_first_trajectory():
    launch_text = LOCALIZATION_LAUNCH.read_text(encoding='utf-8')
    main_text = CARTOGRAPHER_MAIN.read_text(encoding='utf-8')
    pose_graph_text = POSE_GRAPH_2D.read_text(encoding='utf-8')
    navigator_text = ROBOT_NAVIGATOR.read_text(encoding='utf-8')
    callback = main_text.split(
        'void Reset_InitPose_callback', 1)[1].split('void Run()', 1)[0]
    run_body = main_text.split('void Run()', 1)[1].split(
        '}  // namespace', 1)[0]

    assert "'-start_trajectory_with_default_topics=false'" in launch_text
    assert 'node->StartTrajectoryWithDefaultTopics' in callback
    assert 'if (FLAGS_start_trajectory_with_default_topics)' not in callback
    assert 'trajectory_options, authoritative_dock_pose' in callback
    assert 'if (FLAGS_start_trajectory_with_default_topics)' in run_body
    assert 'if (keep_requested_pose)' in pose_graph_text
    assert 'return origin_pose;' in pose_graph_text
    assert 'optimization_problem_->SetTrajectoryAnchored(trajectory_id)' in (
        pose_graph_text)
    optimization_text = (
        POSE_GRAPH_2D.parents[1] / 'optimization' /
        'optimization_problem_2d.cc').read_text(encoding='utf-8')
    assert 'anchored_submaps.insert(' in optimization_text
    assert 'first_submap || frozen || anchored' in optimization_text
    assert "'map_fixed_dock' if authoritative else 'map'" in navigator_text
    node_text = CARTOGRAPHER_NODE.read_text(encoding='utf-8')
    add_trajectory = node_text.split(
        'int Cartographer::AddTrajectory', 1)[1].split(
        'void Cartographer::LaunchSubscribers', 1)[0]
    assert add_trajectory.index(
        'SetInitialPoseAuthoritative') < add_trajectory.index(
        'LaunchSubscribers')


def test_navigator_marks_only_the_fixed_dock_pose_authoritative():
    tree = ast.parse(ROBOT_NAVIGATOR.read_text(encoding='utf-8'))
    navigator_class = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == 'BasicNavigator')
    method = next(
        node for node in navigator_class.body
        if isinstance(node, ast.FunctionDef)
        and node.name == 'setInitialPoseByPoint')

    class FakePoseStamped:
        def __init__(self):
            self.header = types.SimpleNamespace(frame_id=None, stamp=None)
            self.pose = types.SimpleNamespace(
                position=types.SimpleNamespace(x=0.0, y=0.0),
                orientation=types.SimpleNamespace(z=0.0, w=1.0))

    namespace = {'PoseStamped': FakePoseStamped, 'math': math}
    exec(compile(ast.Module(body=[method], type_ignores=[]),
                 str(ROBOT_NAVIGATOR), 'exec'), namespace)
    published = []
    stamp = types.SimpleNamespace(sec=12, nanosec=34)
    navigator = types.SimpleNamespace(
        get_clock=lambda: types.SimpleNamespace(
            now=lambda: types.SimpleNamespace(to_msg=lambda: stamp)),
        setInitialPose=lambda pose: published.append(pose),
    )
    publish = types.MethodType(namespace['setInitialPoseByPoint'], navigator)

    publish(1.0, 2.0, 0.3)
    publish(1.0, 2.0, 0.3, authoritative=True)

    assert [pose.header.frame_id for pose in published] == [
        'map', 'map_fixed_dock']
    assert 'msg.header.frame_id = self.initial_pose.header.frame_id' in (
        ROBOT_NAVIGATOR.read_text(encoding='utf-8'))


def test_dock_startup_accepts_log_score_without_applying_correction():
    server = types.SimpleNamespace(
        _localization_generation=7,
        _localization_generation_lock=threading.RLock(),
        _pose_restore_done=threading.Event(),
        _startup_relocalization_retry_blocked=False,
        post_goal_self_localization_timeout=1.0,
        dock_startup_min_match_score=0.50,
        dock_startup_max_validation_distance=0.50,
        dock_startup_max_validation_yaw=0.30,
        navigation_manager=None,
    )
    server._current_localization_generation = lambda: 7
    server._cartographer_log_snapshot = lambda: None
    server._resolve_startup_pose = lambda: {
        'x': -0.0205,
        'y': 0.0385,
        'theta': 0.0,
        'source': 'dock_pose_from_home_tag_0',
    }
    server._get_localization_status = lambda: {
        'config': NAVIGATION_CONFIG,
        'switching': False,
    }
    server.navigator = types.SimpleNamespace(
        count_subscribers=lambda _topic: 1)
    server._wait_static_map_received = lambda *_args, **_kwargs: True
    server._normalize_angle = lambda angle: angle
    validation_timeouts = []

    def publish(_pose, timeout, _generation, authoritative=False):
        validation_timeouts.append(timeout)
        assert authoritative
        return ({
            'matched': True,
            'accepted': False,
            'reason': 'safety_gate',
            'score': 0.577,
            'origin_score': 0.255,
            'correction_distance': 0.112,
            'correction_yaw': 0.085,
        }, 1)

    server._publish_initial_pose_and_wait_status = publish
    server._dock_startup_scan_validation_ok = types.MethodType(
        _load_method('_dock_startup_scan_validation_ok'), server)
    stable_calls = []
    server._wait_stable_relocalized_pose = lambda pose, *_args, **_kwargs: (
        stable_calls.append(pose) or pose)
    switch_calls = []
    server._switch_to_navigation_localization_if_needed = (
        lambda reason, generation, pose: (
            switch_calls.append((reason, generation, pose)) or True))
    server._try_recover_startup_localization_ready = lambda _context: True
    untrusted = []
    server._mark_pose_untrusted = (
        lambda reason, *_args: untrusted.append(reason))
    server._set_localization_mode = lambda *_args: None

    types.MethodType(
        _load_method('_restore_initial_pose_when_ready_locked'), server)(7)

    assert validation_timeouts == [12.0]
    assert stable_calls == [(-0.0205, 0.0385, 0.0)]
    assert switch_calls == [(
        'scan-validated fixed dock startup pose restored',
        7,
        (-0.0205, 0.0385, 0.0),
    )]
    assert untrusted == []


def test_startup_publish_exception_cannot_create_a_second_trajectory():
    server = types.SimpleNamespace(
        _localization_generation=7,
        _localization_generation_lock=threading.RLock(),
        _pose_restore_done=threading.Event(),
        post_goal_self_localization_timeout=1.0,
        navigation_manager=None,
    )
    server._current_localization_generation = lambda: 7
    server._resolve_startup_pose = lambda: {
        'x': 1.0,
        'y': 2.0,
        'theta': 0.3,
        'source': 'dock_pose_from_home_tag_0',
    }
    server._get_localization_status = lambda: {
        'config': NAVIGATION_CONFIG,
        'switching': False,
    }
    server.navigator = types.SimpleNamespace(
        count_subscribers=lambda _topic: 1)
    server._wait_static_map_received = lambda *_args, **_kwargs: True
    server._normalize_angle = lambda angle: angle
    publishes = []

    def publish(*_args, **_kwargs):
        publishes.append('published')
        raise RuntimeError('publisher failed after send')

    server._publish_initial_pose_and_wait_status = publish
    untrusted = []
    server._mark_pose_untrusted = (
        lambda reason, *_args: untrusted.append(reason))
    recovery_states = []
    server._try_recover_startup_localization_ready = lambda _context: (
        recovery_states.append(server._startup_relocalization_retry_blocked)
        or False)

    types.MethodType(
        _load_method('_restore_initial_pose_when_ready_locked'), server)(7)

    assert publishes == ['published']
    assert server._startup_relocalization_probe_attempts == 1
    assert server._startup_relocalization_retry_blocked
    assert recovery_states == [True]
    assert 'publisher failed after send' in untrusted[-1]


@pytest.mark.parametrize('blocked_by', ['subscriber', 'map'])
def test_early_startup_wait_failure_keeps_the_fixed_dock_seed(blocked_by):
    server = types.SimpleNamespace(
        _localization_generation=7,
        _localization_generation_lock=threading.RLock(),
        _pose_restore_done=threading.Event(),
        _startup_relocalization_seed_pose=None,
        post_goal_self_localization_timeout=1.0,
        navigation_manager=None,
    )
    server._current_localization_generation = lambda: 7
    server._resolve_startup_pose = lambda: {
        'x': -0.0205,
        'y': 0.0385,
        'theta': 0.0,
        'source': 'dock_pose_from_home_tag_0',
    }
    server._get_localization_status = lambda: {
        'config': NAVIGATION_CONFIG,
        'switching': False,
    }
    server._normalize_angle = lambda angle: angle
    server.navigator = types.SimpleNamespace(
        count_subscribers=lambda _topic: int(blocked_by != 'subscriber'))
    server._wait_static_map_received = (
        lambda *_args, **_kwargs: blocked_by != 'map')
    server._prepare_startup_relocalization_retry = (
        lambda *_args: True)
    server._mark_pose_untrusted = lambda *_args: None
    server._try_recover_startup_localization_ready = lambda _context: False
    server._publish_initial_pose_and_wait_status = lambda *_args: pytest.fail(
        'startup must not publish before subscriber and map are ready')

    restore = _load_method('_restore_initial_pose_when_ready_locked')
    if blocked_by == 'subscriber':
        class FastTime:
            now = 0.0

            @classmethod
            def time(cls):
                cls.now += 2.0
                return cls.now

            @staticmethod
            def sleep(_seconds):
                pass

        restore.__globals__['time'] = FastTime

    types.MethodType(restore, server)(7)

    assert server._startup_relocalization_seed_pose == (
        -0.0205, 0.0385, 0.0)


class FakeNavigator:
    def __init__(self):
        self.pose = (1.0, 2.0, 0.3)
        self.requests = []
        self.authoritative_requests = []
        self.next_request_id = 9001
        self.initialpose_subscribers = 1

    def count_subscribers(self, _topic):
        return self.initialpose_subscribers

    def getCurrentPose(self):
        return self.pose

    def setInitialPoseByPoint(self, *pose, authoritative=False):
        self.requests.append(pose)
        self.authoritative_requests.append(bool(authoritative))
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
        self._localization_generation_lock = threading.RLock()
        self._static_map_lock = threading.Lock()
        self._static_map_received = True
        self._static_map_expected_generation = 7
        self._static_map_received_generation = 7
        self._pose_restore_done = threading.Event()
        self._pose_restore_done.set()
        self._pose_trusted = threading.Event()
        self._pose_trusted.set()
        self._manual_relocalization_required = False
        self._startup_relocalization_generation = 7
        self._startup_relocalization_started_monotonic = 10.0
        self._startup_relocalization_request_id = 101
        self._startup_relocalization_expected_pose = (1.0, 2.0, 0.3)
        self._startup_relocalization_seed_pose = (1.0, 2.0, 0.3)
        self._startup_relocalization_probe_attempts = 1
        self._startup_relocalization_probe_exhausted_logged = False
        self._startup_relocalization_rejection_logged_id = None
        self._startup_relocalization_retry_blocked = False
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
        self._last_relocalization_diagnostic = (
            self._last_relocalization_status.copy())
        self._last_localization_failure_reason = None
        self._localization_source = 'fixed_dock_startup'
        self._relocalization_request_context = {}
        self.mode = 'navigation_local_initializing'
        self.config = NAVIGATION_CONFIG
        self.health = (True, '')
        self.trusted_reason = None
        self.navigator = FakeNavigator()
        self._last_pose_health_sample = object()
        self.post_goal_self_localization_min_score = 0.62
        self.post_goal_self_localization_timeout = 1.0
        self.post_goal_self_localization_nontrivial_min_score = 0.65
        self.post_goal_self_localization_min_score_improvement = 0.03
        self.seeded_relocalization_min_origin_score = 0.50
        self.post_goal_self_localization_max_correction_distance = 0.50
        self.post_goal_self_localization_max_correction_yaw = 0.30
        self.post_goal_self_localization_negligible_distance = 0.08
        self.post_goal_self_localization_negligible_yaw = 0.05
        self.manual_relocalization_min_candidate_score = 0.40
        self.manual_relocalization_max_correction_distance = 1.20
        self.manual_relocalization_max_correction_yaw = math.pi / 4.0
        self.dock_startup_min_match_score = 0.50
        self.dock_startup_max_validation_distance = 0.50
        self.dock_startup_max_validation_yaw = 0.30
        self.manual_relocalization_updates = []

    def _get_localization_status(self):
        return {
            'mode': self.mode,
            'config': self.config,
            'switching': self._localization_switching.is_set(),
            'navigation_ready': self._navigation_localization_ready.is_set(),
            'pose_trusted': self._pose_trusted.is_set(),
        }

    def _check_pose_health(self):
        return self.health

    def _current_localization_generation(self):
        return self._localization_generation

    def _normalize_angle(self, angle):
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def _distance_xy(x1, y1, x2, y2):
        return math.hypot(x1 - x2, y1 - y2)

    def _scan_relocalization_status_ok(self, status):
        return status.get('accepted') is True

    def _relocalization_status_matches_pose(self, status, expected_pose):
        requested = status.get('requested_pose', {})
        return (
            requested.get('x'), requested.get('y'), requested.get('yaw')
        ) == expected_pose

    def _set_localization_mode(self, mode, config, generation=None):
        if (
                generation is not None
                and generation != self._localization_generation
        ):
            return False
        self.mode = mode
        self.config = config
        return True

    def _set_manual_relocalization_required(self, required, reason):
        self._manual_relocalization_required = bool(required)
        self.manual_relocalization_updates.append((bool(required), reason))

    def _mark_pose_trusted(self, reason):
        self._pose_trusted.set()
        self.trusted_reason = reason

    def _mark_pose_untrusted(self, reason, generation=None):
        if generation is not None and generation != self._localization_generation:
            return False
        self._pose_trusted.clear()
        self._last_localization_failure_reason = reason
        return True

    def _rollback_manual_initial_pose(self, *_args):
        return False


def _bind_recover(server):
    probe = _load_method('_start_startup_relocalization_probe')
    server._start_startup_relocalization_probe = types.MethodType(
        probe, server)
    commit = _load_method('_commit_navigation_localization_ready')
    server._commit_navigation_localization_ready = types.MethodType(
        commit, server)
    dock_pose_ok = _load_method('_dock_startup_scan_validation_ok')
    server._dock_startup_scan_validation_ok = types.MethodType(
        dock_pose_ok, server)
    method = _load_method('_try_recover_startup_localization_ready')
    server._try_recover_startup_localization_ready = types.MethodType(
        method, server)


def _recover(server, context='test'):
    _bind_recover(server)
    return server._try_recover_startup_localization_ready(context)


def _failure_payload(server, context='navigate_to_pose precheck'):
    server._relocalization_diagnostic_snapshot = types.MethodType(
        _load_method('_relocalization_diagnostic_snapshot'), server)
    server._pose_health_error_code = _load_method(
        '_pose_health_error_code')
    server._classify_relocalization_rejection = types.MethodType(
        _load_method('_classify_relocalization_rejection'), server)
    server._dock_startup_scan_validation_ok = types.MethodType(
        _load_method('_dock_startup_scan_validation_ok'), server)
    return types.MethodType(
        _load_method('_localization_failure_payload'), server)(context)


def test_healthy_startup_pose_recovers_navigation_ready():
    server = FakeServer()

    assert _recover(server)
    assert server._navigation_localization_ready.is_set()
    assert server.mode == 'navigation_local'
    assert server.trusted_reason == 'startup localization recovered after test'


def test_startup_recovery_uses_dock_candidate_only_as_validation():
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
    assert not _recover(ambiguous, 'fixed seed validation mismatch')
    assert ambiguous._startup_relocalization_retry_blocked

    low_origin_score = FakeServer()
    low_origin_score._last_relocalization_status['accepted'] = False
    low_origin_score._last_relocalization_status['reason'] = 'safety_gate'
    low_origin_score._last_relocalization_status['score'] = 0.70
    low_origin_score._last_relocalization_status['origin_score'] = 0.499
    assert _recover(low_origin_score, 'authoritative fixed seed')


def test_saved_or_manual_seed_uses_its_origin_scan_score():
    server = FakeServer()
    seed_ok = types.MethodType(
        _load_method('_scan_relocalization_seed_pose_ok'), server)

    assert seed_ok({'origin_score': 0.548})
    assert not seed_ok({'origin_score': 0.0})
    assert not seed_ok({'origin_score': 0.499})
    assert not seed_ok({'origin_score': float('nan')})
    assert not seed_ok({})


def test_fixed_dock_validation_uses_candidate_as_health_evidence_only():
    server = FakeServer()
    validate = types.MethodType(
        _load_method('_dock_startup_scan_validation_ok'), server)
    log_result = {
        'matched': True,
        'accepted': False,
        'score': 0.577,
        'origin_score': 0.255,
        'correction_distance': 0.112,
        'correction_yaw': 0.085,
    }

    assert validate(log_result)
    assert not validate({**log_result, 'matched': False})
    assert not validate({**log_result, 'score': 0.499})
    assert not validate({**log_result, 'score': float('nan')})
    assert not validate({**log_result, 'correction_distance': 0.501})
    assert not validate({**log_result, 'correction_yaw': 0.301})


def test_manual_map_click_uses_1_2m_and_45_degree_tolerances():
    server = FakeServer()
    within_tolerance = types.MethodType(
        _load_method('_manual_relocalization_within_tolerance'), server)
    server._manual_relocalization_within_tolerance = within_tolerance
    candidate_ok = types.MethodType(
        _load_method('_manual_relocalization_candidate_ok'), server)
    candidate = {
        'matched': True,
        'accepted': False,
        'reason': 'safety_gate',
        'score': 0.40,
        'origin_score': 0.52,
        'correction_distance': 1.20,
        'correction_yaw': math.pi / 4.0,
    }

    assert candidate_ok(candidate)
    assert not candidate_ok({**candidate, 'correction_distance': 1.201})
    assert not candidate_ok({**candidate, 'correction_yaw': math.pi / 4.0 + 0.001})
    assert not candidate_ok({**candidate, 'score': 0.399})
    assert not candidate_ok({**candidate, 'matched': False})


def test_manual_coarse_recheck_confirms_candidate_on_a_second_scan():
    server = FakeServer()
    server._matched_pose_from_status = lambda status: tuple(
        status['matched_pose'][key] for key in ('x', 'y', 'yaw'))
    server._manual_relocalization_pose_within_tolerance = types.MethodType(
        _load_method('_manual_relocalization_pose_within_tolerance'), server)
    recheck_ok = types.MethodType(
        _load_method('_manual_relocalization_recheck_ok'), server)
    status = {
        'matched': True,
        'accepted': False,
        'reason': 'safety_gate',
        'score': 0.41,
        'origin_score': 0.40,
        'correction_distance': 0.02,
        'correction_yaw': 0.01,
        'matched_pose': {'x': 1.08, 'y': 2.0, 'yaw': 0.5},
    }

    assert recheck_ok(status, (1.0, 2.0, 0.0))
    assert not recheck_ok({**status, 'score': 0.399}, (1.0, 2.0, 0.0))
    assert not recheck_ok({**status, 'origin_score': 0.399}, (1.0, 2.0, 0.0))
    assert not recheck_ok({**status, 'accepted': True}, (1.0, 2.0, 0.0))
    assert not recheck_ok({
        **status, 'correction_distance': 0.081}, (1.0, 2.0, 0.0))
    assert not recheck_ok({
        **status, 'correction_yaw': 0.051}, (1.0, 2.0, 0.0))
    assert not recheck_ok({
        **status, 'matched_pose': {'x': 2.201, 'y': 2.0, 'yaw': 0.5}},
        (1.0, 2.0, 0.0))
    assert not recheck_ok({
        **status,
        'matched_pose': {'x': 1.08, 'y': 2.0, 'yaw': math.pi / 4.0 + 0.001}},
        (1.0, 2.0, 0.0))


def test_manual_pose_commits_only_inside_operator_tolerance():
    def prepare(status):
        server = FakeServer()
        events = []
        server._wait_initialpose_subscriber = (
            lambda *_args, **_kwargs: True)
        server._wait_static_map_received = (
            lambda *_args, **_kwargs: True)
        server._publish_initial_pose_and_wait_status = (
            lambda *_args: (status, 12))
        server._manual_relocalization_within_tolerance = types.MethodType(
            _load_method('_manual_relocalization_within_tolerance'), server)
        server._manual_relocalization_pose_within_tolerance = types.MethodType(
            _load_method('_manual_relocalization_pose_within_tolerance'), server)
        server._manual_relocalization_candidate_ok = types.MethodType(
            _load_method('_manual_relocalization_candidate_ok'), server)
        server._matched_pose_from_status = lambda result: tuple(
            result['matched_pose'][key] for key in ('x', 'y', 'yaw'))
        server._wait_stable_relocalized_pose = (
            lambda expected, *_args, **_kwargs: expected)
        server._commit_navigation_localization_ready = (
            lambda *_args, **_kwargs: (
                events.append('commit') or
                server._navigation_localization_ready.set() or True))
        prepare_retry = _load_method(
            '_prepare_startup_relocalization_retry')
        server._prepare_startup_relocalization_retry = types.MethodType(
            prepare_retry, server)
        server._mark_pose_untrusted = (
            lambda *_args: events.append('untrusted'))
        apply_pose = types.MethodType(
            _load_method('_apply_manual_initial_pose_locked'), server)
        return server, events, apply_pose

    valid_status = {
        'matched': True,
        'accepted': True,
        'reason': 'accepted',
        'score': 0.68,
        'origin_score': 0.61,
        'correction_distance': 1.20,
        'correction_yaw': math.pi / 4.0,
        'matched_pose': {'x': 2.199999999, 'y': 2.0, 'yaw': 0.4},
    }
    accepted, accepted_events, apply_accepted = prepare(valid_status)
    apply_accepted(1.0, 2.0, 0.3, 7)
    assert accepted._navigation_localization_ready.is_set()
    assert accepted_events == ['commit']

    rejected_status = {
        **valid_status,
        'correction_distance': 1.201,
    }
    rejected, rejected_events, apply_rejected = prepare(rejected_status)
    apply_rejected(1.0, 2.0, 0.3, 7)
    assert not rejected._navigation_localization_ready.is_set()
    assert rejected.mode == 'navigation_local_initializing'
    assert rejected_events == ['untrusted']

    origin_only_status = {
        **valid_status,
        'matched': False,
        'accepted': False,
        'reason': 'no_match',
        'origin_score': 0.90,
        'correction_distance': 0.0,
        'correction_yaw': 0.0,
    }
    origin_only, origin_only_events, apply_origin_only = prepare(
        origin_only_status)
    apply_origin_only(1.0, 2.0, 0.3, 7)
    assert not origin_only._navigation_localization_ready.is_set()
    assert origin_only_events == ['untrusted']

    unstable, unstable_events, apply_unstable = prepare(valid_status)
    unstable._wait_stable_relocalized_pose = (
        lambda *_args, **_kwargs: None)
    apply_unstable(1.0, 2.0, 0.3, 7)
    assert not unstable._navigation_localization_ready.is_set()
    assert unstable.mode == 'navigation_local_initializing'
    assert unstable._startup_relocalization_generation == 7
    assert unstable._pose_restore_done.is_set()
    assert unstable_events == ['untrusted']


def test_manual_coarse_match_strictly_rechecks_the_matched_pose():
    server = FakeServer()
    requested_pose = (1.0, 2.0, 0.3)
    matched_pose = (2.10, 2.0, 0.4)
    statuses = [
        {
            'matched': True,
            'accepted': False,
            'reason': 'safety_gate',
            'score': 0.41,
            'origin_score': 0.52,
            'correction_distance': 1.10,
            'correction_yaw': 0.10,
            'matched_pose': dict(zip(('x', 'y', 'yaw'), matched_pose)),
        },
        {
            'matched': True,
            'accepted': False,
            'reason': 'safety_gate',
            'score': 0.41,
            'origin_score': 0.40,
            'correction_distance': 0.01,
            'correction_yaw': 0.01,
            'matched_pose': dict(zip(('x', 'y', 'yaw'), matched_pose)),
        },
    ]
    published = []
    stable_expected = []
    server._wait_initialpose_subscriber = lambda *_args, **_kwargs: True
    server._wait_static_map_received = lambda *_args, **_kwargs: True

    def publish(pose, _timeout, _generation):
        published.append(pose)
        return statuses.pop(0), len(published)

    server._publish_initial_pose_and_wait_status = publish
    server._manual_relocalization_within_tolerance = types.MethodType(
        _load_method('_manual_relocalization_within_tolerance'), server)
    server._manual_relocalization_candidate_ok = types.MethodType(
        _load_method('_manual_relocalization_candidate_ok'), server)
    server._manual_relocalization_recheck_ok = types.MethodType(
        _load_method('_manual_relocalization_recheck_ok'), server)
    server._manual_relocalization_pose_within_tolerance = types.MethodType(
        _load_method('_manual_relocalization_pose_within_tolerance'), server)
    server._matched_pose_from_status = lambda status: tuple(
        status['matched_pose'][key] for key in ('x', 'y', 'yaw'))
    server._wait_stable_relocalized_pose = (
        lambda expected, *_args, **_kwargs:
        stable_expected.append(expected) or expected)
    server._commit_navigation_localization_ready = (
        lambda *_args, **_kwargs:
        server._navigation_localization_ready.set() or True)
    apply_pose = types.MethodType(
        _load_method('_apply_manual_initial_pose_locked'), server)

    apply_pose(*requested_pose, 7)

    assert published == [requested_pose, matched_pose]
    assert stable_expected == [matched_pose]
    assert server._navigation_localization_ready.is_set()


def test_two_relocalization_hops_cannot_exceed_total_operator_tolerance():
    server = FakeServer()
    requested_pose = (1.0, 2.0, 0.0)
    first_match = (2.10, 2.0, math.radians(20.0))
    accumulated_match = (2.30, 2.0, math.radians(30.0))
    statuses = [
        {
            'matched': True,
            'accepted': False,
            'reason': 'safety_gate',
            'score': 0.41,
            'origin_score': 0.40,
            'correction_distance': 1.10,
            'correction_yaw': math.radians(20.0),
            'matched_pose': dict(zip(
                ('x', 'y', 'yaw'), first_match)),
        },
        {
            'matched': True,
            'accepted': True,
            'reason': 'accepted',
            'score': 0.68,
            'origin_score': 0.61,
            'correction_distance': 0.20,
            'correction_yaw': math.radians(10.0),
            'matched_pose': dict(zip(
                ('x', 'y', 'yaw'), accumulated_match)),
        },
    ]
    published = []
    untrusted = []
    server._wait_initialpose_subscriber = lambda *_args, **_kwargs: True
    server._wait_static_map_received = lambda *_args, **_kwargs: True

    def publish(pose, _timeout, _generation):
        published.append(pose)
        return statuses.pop(0), len(published)

    server._publish_initial_pose_and_wait_status = publish
    server._manual_relocalization_within_tolerance = types.MethodType(
        _load_method('_manual_relocalization_within_tolerance'), server)
    server._manual_relocalization_pose_within_tolerance = types.MethodType(
        _load_method('_manual_relocalization_pose_within_tolerance'), server)
    server._manual_relocalization_candidate_ok = types.MethodType(
        _load_method('_manual_relocalization_candidate_ok'), server)
    server._manual_relocalization_recheck_ok = types.MethodType(
        _load_method('_manual_relocalization_recheck_ok'), server)
    server._matched_pose_from_status = lambda status: tuple(
        status['matched_pose'][key] for key in ('x', 'y', 'yaw'))
    server._prepare_startup_relocalization_retry = types.MethodType(
        _load_method('_prepare_startup_relocalization_retry'), server)
    server._mark_pose_untrusted = (
        lambda reason, *_args: untrusted.append(reason))
    apply_pose = types.MethodType(
        _load_method('_apply_manual_initial_pose_locked'), server)

    assert not apply_pose(*requested_pose, 7)
    assert published == [requested_pose, first_match]
    assert not server._navigation_localization_ready.is_set()
    assert untrusted == ['manual initial pose did not match the current scan']


def test_rejected_manual_pose_restores_previous_trusted_pose():
    server = FakeServer()
    previous_pose = (0.2, 0.03, 0.04)
    rejected_status = {
        'matched': False,
        'accepted': False,
        'reason': 'no_match',
        'score': 0.0,
        'origin_score': 0.1,
        'correction_distance': 0.0,
        'correction_yaw': 0.0,
    }
    rollbacks = []
    untrusted = []
    server._wait_initialpose_subscriber = lambda *_args, **_kwargs: True
    server._wait_static_map_received = lambda *_args, **_kwargs: True
    server._publish_initial_pose_and_wait_status = (
        lambda *_args: (rejected_status, 12))
    server._manual_relocalization_within_tolerance = types.MethodType(
        _load_method('_manual_relocalization_within_tolerance'), server)
    server._manual_relocalization_candidate_ok = types.MethodType(
        _load_method('_manual_relocalization_candidate_ok'), server)
    server._rollback_post_goal_relocalization = (
        lambda *args: rollbacks.append(args) or True)
    server._commit_navigation_localization_ready = (
        lambda *_args, **_kwargs:
        server._navigation_localization_ready.set() or True)
    server._rollback_manual_initial_pose = types.MethodType(
        _load_method('_rollback_manual_initial_pose'), server)
    server._mark_pose_untrusted = (
        lambda reason, *_args: untrusted.append(reason))
    apply_pose = types.MethodType(
        _load_method('_apply_manual_initial_pose_locked'), server)

    assert not apply_pose(8.0, 9.0, 2.5, 7, previous_pose)
    assert rollbacks == [(
        previous_pose, 'manual initial pose rejected', 7, 12)]
    assert server._navigation_localization_ready.is_set()
    assert untrusted == []


def test_stale_manual_coarse_match_does_not_publish_a_recheck():
    server = FakeServer()
    status = {
        'matched': True,
        'accepted': False,
        'reason': 'safety_gate',
        'score': 0.66,
        'origin_score': 0.18,
        'correction_distance': 0.08,
        'correction_yaw': 0.10,
        'matched_pose': {'x': 1.08, 'y': 2.0, 'yaw': 0.4},
    }
    published = []
    server._wait_initialpose_subscriber = lambda *_args, **_kwargs: True
    server._wait_static_map_received = lambda *_args, **_kwargs: True

    def publish(pose, _timeout, _generation):
        published.append(pose)
        server._localization_generation = 8
        return status, 12

    server._publish_initial_pose_and_wait_status = publish
    server._manual_relocalization_within_tolerance = types.MethodType(
        _load_method('_manual_relocalization_within_tolerance'), server)
    server._manual_relocalization_candidate_ok = types.MethodType(
        _load_method('_manual_relocalization_candidate_ok'), server)
    server._matched_pose_from_status = lambda result: tuple(
        result['matched_pose'][key] for key in ('x', 'y', 'yaw'))
    apply_pose = types.MethodType(
        _load_method('_apply_manual_initial_pose_locked'), server)

    apply_pose(1.0, 2.0, 0.3, 7)

    assert published == [(1.0, 2.0, 0.3)]
    assert not server._navigation_localization_ready.is_set()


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
    server._last_relocalization_status['score'] = 0.49
    assert not _recover(server)
    assert server._startup_relocalization_request_id is None
    assert server._startup_relocalization_retry_blocked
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
    server._startup_relocalization_probe_attempts = 0
    server.navigator.getCurrentPose = lambda: pytest.fail(
        'startup probe must reuse the fixed dock seed')

    assert not _recover(server, 'map editor opened')
    assert server.navigator.requests == [(1.0, 2.0, 0.3)]
    assert server.navigator.authoritative_requests == [True]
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

    stale_map = FakeServer()
    stale_map._startup_relocalization_request_id = None
    stale_map._startup_relocalization_expected_pose = None
    stale_map._static_map_received_generation = 6
    assert not _recover(stale_map, 'stale static map')
    assert stale_map.navigator.requests == []
    assert stale_map._startup_relocalization_request_id is None


def test_missing_probe_result_stops_after_one_published_pose():
    server = FakeServer()
    server._last_relocalization_started = None
    server._last_relocalization_status = None
    server._startup_relocalization_started_monotonic = time.monotonic() - 13.0

    assert not _recover(server, 'dropped result')
    assert server.navigator.requests == []
    assert server._startup_relocalization_request_id is None
    assert server._startup_relocalization_retry_blocked
    assert server._startup_relocalization_probe_exhausted_logged
    assert server._last_localization_failure_reason == (
        'startup relocalization timed out')

    assert not _recover(server, 'later poll')
    assert server.navigator.requests == []


def test_rejected_probe_stops_automatic_trajectory_recreation():
    server = FakeServer()
    server._last_relocalization_status.update({
        'matched': False,
        'accepted': False,
        'reason': 'no_match',
    })

    assert not _recover(server, 'rejected scan')
    assert server.navigator.requests == []
    assert server._startup_relocalization_request_id is None
    assert server._startup_relocalization_retry_blocked

    assert not _recover(server, 'later poll')
    assert server.navigator.requests == []


def test_timeout_recheck_keeps_result_that_arrives_during_commit():
    server = FakeServer()
    server._last_relocalization_started = None
    server._last_relocalization_status = None
    server._startup_relocalization_started_monotonic = time.monotonic() - 13.0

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
                    'matched': True,
                    'score': 0.68,
                    'origin_score': 0.30,
                    'correction_distance': 0.25,
                    'correction_yaw': 0.02,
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
    assert not server._pose_restore_done.is_set()
    assert not server._localization_switching.is_set()
    assert server._startup_relocalization_generation is None
    assert server._startup_relocalization_request_id is None
    assert server._startup_relocalization_expected_pose is None
    assert server._startup_relocalization_seed_pose is None
    assert server._startup_relocalization_probe_attempts == 0
    assert not server._startup_relocalization_probe_exhausted_logged
    assert server._startup_relocalization_rejection_logged_id is None
    assert not server._startup_relocalization_retry_blocked
    assert server._last_relocalization_started is None
    assert server._last_relocalization_status is None
    assert server._last_relocalization_diagnostic is None
    assert server._last_localization_failure_reason is None
    assert server._relocalization_request_context == {}
    assert server._latest_relocalization_trajectory_id == -1


def test_startup_localization_has_no_last_known_pose_or_charge_dependency():
    text = HTTP_SERVER.read_text(encoding='utf-8')
    bootstrap = text.split(
        'def _start_localization_bootstrap', 1)[1].split(
            'def _startup_localization_recovery_loop', 1)[0]

    assert 'last_known_pose' not in text
    assert '_save_pose_to_file' not in text
    assert '_pose_save_loop' not in text
    assert 'POSE_PERSISTENCE_ENABLED' not in text
    assert 'AUTO_RESTORE_LAST_POSE' not in text
    assert 'CHARGING' not in bootstrap
    assert 'docking_client' not in bootstrap
    assert 'target=self._restore_initial_pose_when_ready' in bootstrap


def test_navigation_config_switch_requires_fresh_scan_and_stable_pose():
    def prepare(origin_score, stable=True, bump_generation=False):
        server = FakeServer()
        server.mode = 'startup_global'
        server.config = 'startup_localization.lua'
        server._navigation_localization_ready.clear()
        server._pose_trusted.clear()
        server.navigation_manager = FakeNavigationManager()
        server._wait_initialpose_subscriber = (
            lambda *_args, **_kwargs: True)
        server._wait_static_map_received = (
            lambda *_args, **_kwargs: True)
        server._publish_initial_pose_and_wait_status = lambda *_args, **_kwargs: ({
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

    blocked = FakeServer()
    blocked.health = (False, 'TF stale')
    _bind_recover(blocked)
    assert not types.MethodType(enforce, blocked)('navigate test')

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
            'def _resolve_startup_pose', 1)[0]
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
    assert '_maybe_trigger_dock_startup_recovery(' not in text


def _invoke_save_map_handler(server, payload):
    handler = _load_method('_handle_save_map')
    handler.__globals__.update({
        'MAP_BASE_DIR': '/maps/',
        'jsonify': lambda data: data,
        'request': types.SimpleNamespace(get_json=lambda: payload),
    })
    return types.MethodType(handler, server)()


def test_save_map_cannot_finish_a_navigation_localization_trajectory():
    calls = []
    server = types.SimpleNamespace(
        navigation_manager=types.SimpleNamespace(
            save_pbstream_and_pgm=lambda path: calls.append(
                ('save', path)) or 0),
        _relocalization_transaction_lock=threading.RLock(),
        _get_localization_status=lambda: {
            'mode': 'navigation_local',
            'config': NAVIGATION_CONFIG,
            'switching': False,
            'navigation_ready': True,
        },
        _stop_bag_record=lambda: calls.append(('stop_bag',)),
    )

    payload, status_code = _invoke_save_map_handler(
        server, {'map_name': 'myfloor3'})

    assert status_code == 409
    assert payload['error_code'] == 'map_save_not_allowed_in_localization'
    assert payload['localization']['navigation_ready'] is True
    assert calls == []


def test_mapping_save_finishes_trajectory_only_after_marking_not_ready():
    calls = []
    localization = {
        'mode': 'mapping',
        'config': 'mapping',
        'switching': False,
        'navigation_ready': False,
    }

    def begin(mode, config):
        calls.append(('begin', mode, config))
        localization.update(
            mode=mode, config=config, navigation_ready=False)
        return 8

    server = types.SimpleNamespace(
        navigation_manager=types.SimpleNamespace(
            save_pbstream_and_pgm=lambda path: calls.append(
                ('save', path)) or 0),
        _relocalization_transaction_lock=threading.RLock(),
        _get_localization_status=lambda: dict(localization),
        _begin_localization_transition=begin,
        _mark_pose_untrusted=lambda reason, generation: calls.append(
            ('untrusted', reason, generation)),
        _stop_bag_record=lambda: calls.append(('stop_bag',)),
    )

    payload = _invoke_save_map_handler(
        server, {'map_name': 'myfloor3'})

    assert payload['status'] == 'success'
    assert payload['navigation_ready'] is False
    assert payload['requires_map_reload'] is True
    assert calls == [
        ('begin', 'map_saving', 'map_saving'),
        ('untrusted', 'map save started for myfloor3', 8),
        ('stop_bag',),
        ('save', '/maps/myfloor3'),
    ]


def test_mapping_save_reports_write_state_service_unavailable_as_json():
    localization = {
        'mode': 'mapping',
        'config': 'mapping',
        'switching': False,
        'navigation_ready': False,
    }
    server = types.SimpleNamespace(
        navigation_manager=types.SimpleNamespace(
            save_pbstream_and_pgm=lambda _path: {
                'code': -2,
                'error_code': 'map_save_service_unavailable',
                'message': 'Cartographer /write_state is unavailable.',
            }),
        _relocalization_transaction_lock=threading.RLock(),
        _get_localization_status=lambda: dict(localization),
        _begin_localization_transition=lambda mode, config: (
            localization.update(mode=mode, config=config) or 9),
        _mark_pose_untrusted=lambda *_args: None,
        _stop_bag_record=lambda: None,
    )

    payload, status_code = _invoke_save_map_handler(
        server, {'map_name': 'myfloor3'})

    assert status_code == 503
    assert payload['status'] == 'error'
    assert payload['error_code'] == 'map_save_service_unavailable'
    assert payload['reason'] == 'Cartographer /write_state is unavailable.'
    assert payload['requires_map_reload'] is True


def test_mapping_save_manager_exception_is_always_structured_json():
    localization = {
        'mode': 'update_mapping',
        'config': 'update_mapping',
        'switching': False,
        'navigation_ready': False,
    }

    def raise_save_error(_path):
        raise RuntimeError('write_state client creation failed')

    server = types.SimpleNamespace(
        navigation_manager=types.SimpleNamespace(
            save_pbstream_and_pgm=raise_save_error),
        _relocalization_transaction_lock=threading.RLock(),
        _get_localization_status=lambda: dict(localization),
        _begin_localization_transition=lambda mode, config: (
            localization.update(mode=mode, config=config) or 10),
        _mark_pose_untrusted=lambda *_args: None,
        _stop_bag_record=lambda: None,
    )

    payload, status_code = _invoke_save_map_handler(
        server, {'map_name': 'myfloor3'})

    assert status_code == 500
    assert payload['status'] == 'error'
    assert payload['error_code'] == 'map_save_failed'
    assert 'write_state client creation failed' in payload['reason']
    assert payload['requires_map_reload'] is True


@pytest.mark.parametrize('expected_code', [
    'manual_relocalization_required',
    'localization_switching',
    'mapping_active',
    'map_reload_required',
    'startup_localization_pending',
    'tf_unavailable',
    'tf_stale',
    'pose_invalid',
    'pose_out_of_bounds',
    'pose_jump',
    'relocalization_no_match',
    'relocalization_score_too_low',
    'relocalization_distance_exceeded',
    'relocalization_yaw_exceeded',
    'relocalization_score_improvement_too_low',
    'relocalization_validation_failed',
    'relocalization_timeout',
    'startup_pose_unstable',
    'relocalization_pending',
    'localization_not_ready',
])
def test_localization_failure_payload_explains_every_navigation_block(
        expected_code):
    server = FakeServer()
    server._navigation_localization_ready.clear()
    server._pose_trusted.clear()
    server._manual_relocalization_required = False
    server._localization_switching.clear()
    server._pose_restore_done.set()
    server._startup_relocalization_request_id = None
    server._last_relocalization_diagnostic = None
    server._last_localization_failure_reason = None
    server.health = (True, '')

    if expected_code == 'manual_relocalization_required':
        server._manual_relocalization_required = True
    elif expected_code == 'localization_switching':
        server._localization_switching.set()
    elif expected_code == 'mapping_active':
        server.mode = 'mapping'
    elif expected_code == 'map_reload_required':
        server.mode = 'map_saving'
    elif expected_code == 'startup_localization_pending':
        server._pose_restore_done.clear()
    elif expected_code == 'relocalization_pending':
        server._startup_relocalization_request_id = 123
    elif expected_code == 'relocalization_no_match':
        server._last_relocalization_diagnostic = {
            'reason': 'no_match',
            'matched': False,
            'accepted': False,
            'score': 0.0,
            'origin_score': 0.25,
        }
    elif expected_code in {
            'relocalization_score_too_low',
            'relocalization_distance_exceeded',
            'relocalization_yaw_exceeded',
            'relocalization_score_improvement_too_low',
            'relocalization_validation_failed',
    }:
        server._last_relocalization_diagnostic = {
            'source': 'fixed_dock_startup',
            'reason': 'safety_gate',
            'matched': True,
            'accepted': False,
            'score': 0.60,
            'origin_score': 0.28,
            'correction_distance': 0.11,
            'correction_yaw': 0.08,
        }
        if expected_code == 'relocalization_score_too_low':
            server._last_relocalization_diagnostic['score'] = 0.49
        elif expected_code == 'relocalization_distance_exceeded':
            server._last_relocalization_diagnostic[
                'correction_distance'] = 0.51
        elif expected_code == 'relocalization_yaw_exceeded':
            server._last_relocalization_diagnostic['correction_yaw'] = 0.31
        elif expected_code == 'relocalization_score_improvement_too_low':
            server._last_relocalization_diagnostic.update({
                'source': 'automatic_relocalization',
                'score': 0.66,
                'origin_score': 0.65,
            })
        elif expected_code == 'relocalization_validation_failed':
            server._last_relocalization_diagnostic.pop('correction_yaw')
    elif expected_code == 'relocalization_timeout':
        server._last_localization_failure_reason = (
            'startup relocalization timed out')
    elif expected_code == 'startup_pose_unstable':
        server._last_relocalization_diagnostic = {
            'source': 'fixed_dock_startup',
            'reason': 'safety_gate',
            'matched': True,
            'accepted': False,
            'score': 0.577,
            'origin_score': 0.255,
            'correction_distance': 0.112,
            'correction_yaw': 0.085,
        }
        server._last_localization_failure_reason = (
            'startup pose restore did not produce a stable pose')
    else:
        reasons = {
            'tf_unavailable': 'TF map->base_link unavailable',
            'tf_stale': 'TF map->base_link is stale (2.10s)',
            'pose_invalid': 'Pose has non-finite coordinates',
            'pose_out_of_bounds': 'Pose out of map bounds (99.0, 99.0)',
            'pose_jump': 'Pose jump detected',
        }
        if expected_code in reasons:
            server.health = (False, reasons[expected_code])

    payload = _failure_payload(server)

    assert payload['accepted'] is False
    assert payload['error'] == 'Robot localization is not ready'
    assert payload['error_code'] == expected_code
    assert payload['message']
    assert payload['reason']
    assert payload['context'] == 'navigate_to_pose precheck'
    assert payload['localization'] == {
        'mode': server.mode,
        'config': server.config,
        'switching': server._localization_switching.is_set(),
        'navigation_ready': False,
        'pose_trusted': False,
    }
    assert isinstance(payload['relocalization'], dict)
    if expected_code.startswith('relocalization_') and expected_code not in {
            'relocalization_no_match',
            'relocalization_pending',
            'relocalization_timeout',
            'startup_pose_unstable',
    }:
        assert payload['relocalization']['reason'] == 'safety_gate'


def test_manual_source_and_active_request_classify_localization_failure():
    manual_pending = FakeServer()
    manual_pending.mode = 'manual_initial_pose_pending'
    manual_pending._navigation_localization_ready.clear()
    manual_pending._last_relocalization_diagnostic = {
        'source': 'manual_initial_pose',
        'reason': 'no_match',
        'matched': False,
        'accepted': False,
    }
    pending_payload = _failure_payload(manual_pending)
    assert pending_payload['error_code'] == 'relocalization_pending'
    assert 'selected initial pose' in pending_payload['message']

    manual_result = FakeServer()
    manual_result._navigation_localization_ready.clear()
    manual_result._startup_relocalization_request_id = None
    manual_result._last_relocalization_diagnostic = {
        'source': 'manual_initial_pose',
        'reason': 'no_match',
        'matched': False,
        'accepted': False,
    }
    manual_payload = _failure_payload(manual_result)
    assert manual_payload['error_code'] == 'relocalization_no_match'
    assert 'selected initial pose' in manual_payload['message']

    active_request = FakeServer()
    active_request._navigation_localization_ready.clear()
    active_request._startup_relocalization_request_id = 202
    active_request._last_relocalization_diagnostic = {
        'source': 'fixed_dock_startup',
        'reason': 'no_match',
        'matched': False,
        'accepted': False,
    }
    active_payload = _failure_payload(active_request)
    assert active_payload['error_code'] == 'relocalization_pending'
    assert active_payload['reason'] == (
        'waiting for Cartographer relocalization result')


def test_all_navigation_handlers_return_the_detailed_localization_error():
    text = HTTP_SERVER.read_text(encoding='utf-8')
    handler_boundaries = [
        ('_handle_navigate_to_pose', '_handle_follow_waypoints'),
        ('_handle_follow_waypoints', '_handle_go_home'),
        ('_handle_go_home', '_handle_check_reachability'),
    ]

    for handler, next_handler in handler_boundaries:
        body = text.split(f'def {handler}', 1)[1].split(
            f'def {next_handler}', 1)[0]
        assert '_localization_required_navigation_error(' in body
        assert "jsonify({'error': 'Robot localization is not ready'})" not in body


def test_change_map_discards_static_map_from_previous_generation():
    text = HTTP_SERVER.read_text(encoding='utf-8')
    body = text.split('def _handle_change_map', 1)[1].split(
        'def set_nav_handle', 1)[0]

    reset_index = body.index('self._static_map_received = False')
    assert body.rfind('with self._static_map_lock:', 0, reset_index) >= 0
    assert reset_index < body.index('self.navigation_manager.change_map(')
    assert "data.get('use_dock_pose') is True" in body
    assert '"manual_initial_pose_pending"' in body
    assert "'requires_initial_pose': True" in body
    assert body.index('if use_dock_pose:') < body.index(
        'target=self._restore_initial_pose_when_ready')


def test_old_static_map_generation_callback_cannot_mark_map_ready():
    class MapChecker:
        calls = []

        @classmethod
        def set_map(cls, data, info):
            cls.calls.append((data, info))

    origin = types.SimpleNamespace(
        position=types.SimpleNamespace(x=0.0, y=0.0, z=0.0))
    msg = types.SimpleNamespace(
        info=types.SimpleNamespace(
            width=2, height=1, resolution=0.05, origin=origin),
        data=[0, 100])
    server = types.SimpleNamespace(
        _static_map_lock=threading.Lock(),
        _static_map_expected_generation=8,
        _static_map_received=False,
        _static_map_received_generation=None,
        static_map_checker=MapChecker())
    callback = types.MethodType(
        _load_method('_static_map_callback'), server)

    callback(msg, 7)
    assert not server._static_map_received
    assert server._static_map_received_generation is None
    assert MapChecker.calls == []

    callback(msg, 8)
    assert server._static_map_received
    assert server._static_map_received_generation == 8
    assert len(MapChecker.calls) == 1


def test_failed_post_goal_rollback_does_not_block_next_single_or_queue():
    server = FakeServer()
    server.mode = 'navigation_local'
    server._navigation_localization_ready.set()
    server._manual_relocalization_required = True
    server._relocalization_transaction_is_current = lambda *_args: True
    server._publish_initial_pose_and_wait_status = lambda *_args: (None, None)
    server._mark_pose_untrusted = lambda reason, *_args: setattr(
        server, 'untrusted_reason', reason)

    rollback = types.MethodType(
        _load_method('_rollback_post_goal_relocalization'), server)
    assert not rollback((1.0, 2.0, 0.3), 'post-goal test', 7, 12)
    assert not server._manual_relocalization_required

    enforce = types.MethodType(
        _load_method('_enforce_pose_health_or_lock'), server)
    assert enforce('navigate_to_pose precheck')
    assert enforce('follow_waypoints precheck')


def test_stale_rollback_cannot_mutate_newer_localization():
    server = FakeServer()
    server._manual_relocalization_required = True
    untrusted = []
    server._relocalization_transaction_is_current = lambda *_args: True

    def stale_publish(*_args):
        server._localization_generation = 8
        return None, 12

    server._publish_initial_pose_and_wait_status = stale_publish
    server._mark_pose_untrusted = (
        lambda reason, *_args: untrusted.append(reason))
    rollback = types.MethodType(
        _load_method('_rollback_post_goal_relocalization'), server)

    assert not rollback((1.0, 2.0, 0.3), 'stale rollback', 7, 11)
    assert server._manual_relocalization_required
    assert untrusted == []


def test_cartographer_status_echoes_initial_pose_request_id():
    node = CARTOGRAPHER_NODE.read_text(encoding='utf-8')
    node_main = CARTOGRAPHER_MAIN.read_text(encoding='utf-8')
    navigator = ROBOT_NAVIGATOR.read_text(encoding='utf-8')

    assert node.count('<< ",\\\"request_id\\\":" << request_id') == 2
    assert 'msg->header.stamp.sec' in node_main
    assert 'msg->header.stamp.nanosec' in node_main
    assert 'trajectory_id, requested_pose, request_id' in node_main
    assert 'int(pose.header.stamp.sec) * 1_000_000_000' in navigator


def test_relocalization_waits_are_bound_to_the_published_request_id():
    server = FakeServer()
    calls = []
    server._normalize_angle = lambda angle: angle
    server._wait_for_relocalization_start = (
        lambda pose, request_id, *_args:
        calls.append(('start', pose, request_id)) or {'trajectory_id': 3})
    server._wait_for_relocalization_status = (
        lambda trajectory_id, pose, request_id, *_args:
        calls.append(('result', trajectory_id, pose, request_id)) or
        {'accepted': True})
    publish = types.MethodType(
        _load_method('_publish_initial_pose_and_wait_status'), server)

    status, trajectory_id = publish((1.0, 2.0, 0.3), 1.0)

    assert status == {'accepted': True}
    assert trajectory_id == 3
    assert calls == [
        ('start', (1.0, 2.0, 0.3), 9001),
        ('result', 3, (1.0, 2.0, 0.3), 9001),
    ]


def test_new_localization_generation_cancels_publish_status_and_stability():
    server = FakeServer()
    server._localization_generation = 8
    stale_generation = 7

    publish = types.MethodType(
        _load_method('_publish_initial_pose_and_wait_status'), server)
    assert publish(
        (1.0, 2.0, 0.3), 1.0, stale_generation) == (None, None)
    assert server.navigator.requests == []

    wait_status = types.MethodType(
        _load_method('_wait_for_relocalization_status'), server)
    assert wait_status(
        3, (1.0, 2.0, 0.3), 101,
        time.monotonic(), 1.0, stale_generation) is None

    server._check_pose_health = lambda: pytest.fail(
        'stale stability wait must stop before checking pose health')
    wait_stable = types.MethodType(
        _load_method('_wait_stable_relocalized_pose'), server)
    assert wait_stable(
        (1.0, 2.0, 0.3), 'stale test', 1.0,
        abort_on_cancel=False,
        localization_generation=stale_generation) is None
