import ast
from pathlib import Path
import threading
import types


PACKAGE = Path(__file__).resolve().parents[1] / 'robot_server'
HTTP_SERVER = PACKAGE / 'http_server.py'
HTTP_SERVER_V2 = PACKAGE / 'http_server_v2.py'


def _load_method(path, class_name, method_name, namespace=None):
    tree = ast.parse(path.read_text(encoding='utf-8'))
    class_node = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == class_name)
    method = next(
        node for node in class_node.body
        if isinstance(node, ast.FunctionDef) and node.name == method_name)
    values = dict(namespace or {})
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), 'exec'), values)
    return values[method_name]


class _FakeThread:
    def __init__(self):
        self.start_calls = 0
        self.alive = False

    def start(self):
        self.start_calls += 1
        self.alive = True

    def is_alive(self):
        return self.alive


def test_executor_starts_once_from_explicit_runtime_start():
    server = types.SimpleNamespace(
        _executor_state_lock=threading.Lock(),
        _executor_started=False,
        _executor_failed=threading.Event(),
        _executor_failure_reason=None,
        spin_thread=_FakeThread(),
    )
    start_executor = types.MethodType(
        _load_method(HTTP_SERVER, 'NavigationServer', '_start_ros_executor'),
        server)

    assert start_executor() is True
    assert start_executor() is False
    assert server.spin_thread.start_calls == 1


def test_navigation_manager_is_bound_before_executor_and_bootstrap():
    calls = []
    manager = object()
    server = types.SimpleNamespace(navigation_manager=None)

    def start_executor():
        assert server.navigation_manager is manager
        calls.append('executor')

    def start_bootstrap():
        assert server.navigation_manager is manager
        calls.append('bootstrap')

    server._start_ros_executor = start_executor
    server._start_localization_bootstrap = start_bootstrap
    bind = types.MethodType(_load_method(
        HTTP_SERVER, 'NavigationServer', 'set_nav_handle',
        {'SlamProcessManager': object}), server)

    bind(manager)

    assert calls == ['executor', 'bootstrap']


def test_executor_exception_blocks_navigation_and_requests_restart():
    class _Executor:
        def spin(self):
            raise RuntimeError('destroy requested')

    class _Logger:
        def info(self, *_args):
            pass

        def exception(self, *_args):
            pass

    class _TaskManager:
        def __init__(self):
            self.failure = None
            self.cancelled = False

        def _set_navigation_failure(self, code, reason):
            self.failure = (code, reason)

        def cancel(self):
            self.cancelled = True

    ready = threading.Event()
    ready.set()
    restarts = []
    server = types.SimpleNamespace(
        executor=_Executor(),
        _shutdown_requested=threading.Event(),
        _executor_state_lock=threading.Lock(),
        _executor_failure_reason=None,
        _executor_failed=threading.Event(),
        _navigation_localization_ready=ready,
        _mark_pose_untrusted=lambda reason: setattr(server, 'untrusted', reason),
        task_manager=_TaskManager(),
        _executor_failure_callback=lambda: restarts.append(True),
    )
    spin = types.MethodType(_load_method(
        HTTP_SERVER, 'NavigationServer', '_global_ros_spin',
        {'logger': _Logger()}), server)

    spin()

    assert server._executor_failed.is_set()
    assert not ready.is_set()
    assert server.task_manager.failure[0] == 'ROS_EXECUTOR_FAILED'
    assert server.task_manager.cancelled is True
    assert restarts == [True]


def test_late_map_only_reschedules_recoverable_generation():
    calls = []
    server = types.SimpleNamespace(
        _amcl_bootstrap_state='waiting_map',
        _schedule_amcl_bootstrap=lambda generation: calls.append(generation),
    )
    on_map = types.MethodType(_load_method(
        HTTP_SERVER_V2, 'NavigationServerV2', '_on_static_map_ready'), server)

    on_map(7)
    server._amcl_bootstrap_state = 'convergence_failed'
    on_map(8)

    assert calls == [7]


def test_executor_fault_is_reported_as_service_unavailable():
    server = types.SimpleNamespace(
        _get_localization_status=lambda: {'process_state': 'LOCALIZATION'},
        _executor_health=lambda: (False, 'ROS executor failed: destroy requested'),
        _localization_switching=threading.Event(),
        _pose_restore_done=threading.Event(),
        _amcl_runtime_health=lambda **_kwargs: (False, 'no AMCL sample'),
        _relocalization_diagnostic_snapshot=lambda: {},
    )
    payload = types.MethodType(_load_method(
        HTTP_SERVER_V2, 'NavigationServerV2', '_localization_failure_payload'),
        server)('navigation request')

    assert payload['error_code'] == 'ros_executor_failed'
    assert payload['retryable'] is True
    assert 'destroy requested' in payload['reason']
