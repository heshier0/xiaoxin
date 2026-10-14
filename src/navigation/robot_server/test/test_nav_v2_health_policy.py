from robot_server.localization_health import evaluate_amcl_freshness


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


def _load_runtime_health_method():
    import ast
    from pathlib import Path

    source = Path(__file__).resolve().parents[1] / 'robot_server' / 'http_server_v2.py'
    tree = ast.parse(source.read_text(encoding='utf-8'))
    cls = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == 'NavigationServerV2')
    method = next(
        node for node in cls.body
        if isinstance(node, ast.FunctionDef) and node.name == '_amcl_runtime_health')
    ns = {'evaluate_amcl_freshness': evaluate_amcl_freshness}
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
