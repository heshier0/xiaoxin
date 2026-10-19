from robot_server.localization_health import evaluate_amcl_freshness
import pytest


def test_amcl_soft_stale_requests_refresh_without_rejecting_navigation():
    decision = evaluate_amcl_freshness(12.19, 3.0, 15.0)
    assert decision.usable is True
    assert decision.should_refresh is True
    assert decision.hard_stale is False


def test_amcl_hard_stale_is_rejected():
    decision = evaluate_amcl_freshness(16.0, 3.0, 15.0)
    assert decision.usable is False
    assert decision.should_refresh is True
    assert decision.hard_stale is True


def test_amcl_fresh_sample_needs_no_refresh():
    decision = evaluate_amcl_freshness(1.0, 3.0, 30.0)
    assert decision.usable is True
    assert decision.should_refresh is False


def _load_runtime_health_method(method_name='_amcl_runtime_health', **extra_globals):
    import ast
    from pathlib import Path

    source = Path(__file__).resolve().parents[1] / 'robot_server' / 'http_server_v2.py'
    tree = ast.parse(source.read_text(encoding='utf-8'))
    cls = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == 'NavigationServerV2')
    method = next(
        node for node in cls.body
        if isinstance(node, ast.FunctionDef) and node.name == method_name)
    ns = {'evaluate_amcl_freshness': evaluate_amcl_freshness}
    ns.update(extra_globals)
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), 'exec'), ns)
    return ns[method.name]


def _sample(age, seq=1):
    return {
        'age_sec': age,
        'seq': seq,
        'std_x': 0.1,
        'std_y': 0.1,
        'std_yaw': 0.1,
    }


def test_runtime_health_refreshes_soft_stale_within_same_precheck():
    import types

    server = types.SimpleNamespace(
        navigation_manager=None,
        amcl_max_age_sec=3.0,
        amcl_hard_max_age_sec=15.0,
        amcl_refresh_wait_sec=1.2,
    )
    server._amcl_snapshot = lambda: _sample(12.19, 5)
    server._startup_dock_drift = lambda sample: None
    server._request_amcl_nomotion_update = lambda: True
    server._wait_for_amcl_sample_after = lambda seq, timeout: _sample(0.1, seq + 1)
    server._amcl_covariance_ok = lambda sample, startup=False: True
    server._check_pose_health = lambda: (True, '')

    method = _load_runtime_health_method()
    ok, reason = method(server, require_converged=False, refresh_stale=True)

    assert ok is True
    assert 'healthy' in reason


def test_runtime_health_does_not_reject_soft_stale_when_refresh_service_is_busy():
    import types

    server = types.SimpleNamespace(
        navigation_manager=None,
        amcl_max_age_sec=3.0,
        amcl_hard_max_age_sec=15.0,
        amcl_refresh_wait_sec=1.2,
    )
    server._amcl_snapshot = lambda: _sample(12.19, 5)
    server._startup_dock_drift = lambda sample: None
    server._request_amcl_nomotion_update = lambda: False
    server._wait_for_amcl_sample_after = lambda *_args: None
    server._amcl_covariance_ok = lambda sample, startup=False: True
    server._check_pose_health = lambda: (True, '')

    method = _load_runtime_health_method()
    ok, reason = method(server, require_converged=False, refresh_stale=True)

    assert ok is True
    assert 'soft-stale' in reason


@pytest.mark.parametrize('publish_after,covariance_ok,tf_ok,expected', [
    (1.3, True, True, True),
    (None, True, True, False),
    (1.3, False, True, False),
    (1.3, True, False, False),
])
def test_stationary_amcl_refresh_is_bounded_and_preserves_health_checks(
        publish_after, covariance_ok, tf_ok, expected):
    import ast
    from pathlib import Path
    from types import MethodType, SimpleNamespace

    source = Path(__file__).resolve().parents[1] / 'robot_server' / 'http_server_v2.py'
    tree = ast.parse(source.read_text(encoding='utf-8'))
    wait_setting = next(
        node.value for node in ast.walk(tree)
        if isinstance(node, ast.Assign)
        and isinstance(node.targets[0], ast.Attribute)
        and node.targets[0].attr == 'amcl_refresh_wait_sec')
    default_wait = ast.literal_eval(wait_setting.args[1])
    clock = SimpleNamespace(now=100.0)

    def advance(seconds):
        clock.now += seconds

    fake_time = SimpleNamespace(monotonic=lambda: clock.now, sleep=advance)
    requests = []
    client = SimpleNamespace(
        service_is_ready=lambda: True,
        call_async=lambda request: requests.append(clock.now))
    server = SimpleNamespace(
        navigation_manager=None,
        amcl_max_age_sec=3.0,
        amcl_hard_max_age_sec=15.0,
        amcl_refresh_wait_sec=default_wait,
        amcl_refresh_poll_sec=0.05,
        _amcl_nomotion_update_client=client,
        _amcl_nomotion_update_last=0.0,
    )

    def snapshot():
        elapsed = clock.now - 100.0
        if publish_after is not None and elapsed >= publish_after:
            return _sample(0.05, 6)
        return _sample(20.0 + elapsed, 5)

    server._amcl_snapshot = snapshot
    server._startup_dock_drift = lambda sample: None
    server._amcl_covariance_ok = lambda sample, startup=False: covariance_ok
    server._check_pose_health = lambda: (tf_ok, 'TF unavailable')
    for name in ('_wait_for_amcl_sample_after', '_request_amcl_nomotion_update'):
        method = _load_runtime_health_method(
            name, time=fake_time, Empty=SimpleNamespace(Request=lambda: object()))
        setattr(server, name, MethodType(method, server))

    ok, reason = _load_runtime_health_method()(server, refresh_stale=True)

    assert ok is expected
    assert len(requests) >= 2
    assert all(b - a >= 1.0 for a, b in zip(requests, requests[1:]))
    assert clock.now - 100.0 <= default_wait + server.amcl_refresh_poll_sec
    if publish_after is None:
        assert 'hard-stale' in reason
    elif not covariance_ok:
        assert 'covariance' in reason
    elif not tf_ok:
        assert reason == 'TF unavailable'


def test_confirmed_dock_drift_guard_rejects_false_amcl_convergence():
    import ast
    from pathlib import Path
    from types import SimpleNamespace
    import math

    source = Path(__file__).resolve().parents[1] / 'robot_server' / 'http_server_v2.py'
    tree = ast.parse(source.read_text(encoding='utf-8'))
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef)
               and n.name == 'NavigationServerV2')
    method = next(n for n in cls.body if isinstance(n, ast.FunctionDef)
                  and n.name == '_startup_dock_drift')
    ns = {'math': math}
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), 'exec'), ns)
    drift = ns[method.name]
    server = SimpleNamespace(
        _startup_dock_prior=(-0.02, 0.038, 0.0),
        _startup_dock_guard_active=True)

    assert drift(server, {'x': 0.03, 'y': 0.11}) is None
    assert drift(server, {'x': 0.856, 'y': 0.136}) > 0.8
    server._startup_dock_guard_active = False
    assert drift(server, {'x': 0.856, 'y': 0.136}) is None
