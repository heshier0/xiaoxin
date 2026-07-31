import ast
import os
from pathlib import Path
import sys
import types


SOURCE = (
    Path(__file__).parents[1]
    / 'robot_server'
    / 'slam_process_manager.py'
)


class FakeLogger:
    def info(self, _message):
        pass

    def error(self, _message):
        pass


class FakeExecutor:
    def add_node(self, _node):
        pass

    def remove_node(self, _node):
        pass


class WriteState:
    class Request:
        pass


def _load_method(name, spin):
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    method = next(
        node
        for item in tree.body
        if isinstance(item, ast.ClassDef)
        and item.name == 'SlamProcessManager'
        for node in item.body
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef))
        and node.name == name
    )
    namespace = {
        'SingleThreadedExecutor': FakeExecutor,
        'WRITE_STATE_RESPONSE_WAIT_SEC': 10.0,
        'WRITE_STATE_SERVICE_WAIT_SEC': 5.0,
        'logger': FakeLogger(),
        'os': os,
        'rclpy': types.SimpleNamespace(spin_until_future_complete=spin),
    }
    exec(compile(
        ast.Module(body=[method], type_ignores=[]),
        str(SOURCE),
        'exec',
    ), namespace)
    return namespace[name]


def _manager(client, spin=lambda *_args, **_kwargs: None):
    manager = types.SimpleNamespace(
        node=types.SimpleNamespace(
            create_client=lambda *_args: client,
            get_logger=lambda: FakeLogger(),
        ),
    )
    manager._call_write_state_service = types.MethodType(
        _load_method('_call_write_state_service', spin),
        manager,
    )
    manager.save_pbstream_and_pgm = types.MethodType(
        _load_method('save_pbstream_and_pgm', spin),
        manager,
    )
    return manager


def _install_write_state_stub(monkeypatch):
    service_module = types.ModuleType('cartographer_ros_msgs.srv')
    service_module.WriteState = WriteState
    package_module = types.ModuleType('cartographer_ros_msgs')
    package_module.srv = service_module
    monkeypatch.setitem(sys.modules, 'cartographer_ros_msgs', package_module)
    monkeypatch.setitem(
        sys.modules, 'cartographer_ros_msgs.srv', service_module)


def test_write_state_service_wait_has_a_total_timeout(monkeypatch):
    _install_write_state_stub(monkeypatch)
    wait_timeouts = []
    client = types.SimpleNamespace(
        wait_for_service=lambda timeout_sec: (
            wait_timeouts.append(timeout_sec) or False),
    )

    result = _manager(client).save_pbstream_and_pgm('/maps/myfloor3')

    assert wait_timeouts == [5.0]
    assert result['code'] == -2
    assert result['error_code'] == 'map_save_service_unavailable'


def test_write_state_future_exception_cannot_reuse_an_old_success(monkeypatch):
    _install_write_state_stub(monkeypatch)

    class FailedFuture:
        def done(self):
            return True

        def result(self):
            raise RuntimeError('transport failed')

    client = types.SimpleNamespace(
        wait_for_service=lambda timeout_sec: True,
        call_async=lambda _request: FailedFuture(),
    )

    result = _manager(client).save_pbstream_and_pgm('/maps/myfloor3')

    assert result['code'] == -3
    assert result['error_code'] == 'map_save_failed'
    assert 'transport failed' in result['message']


def test_write_state_timeout_and_cartographer_message_are_preserved(
        monkeypatch):
    _install_write_state_stub(monkeypatch)
    timed_out_future = types.SimpleNamespace(done=lambda: False)
    timed_out_client = types.SimpleNamespace(
        wait_for_service=lambda timeout_sec: True,
        call_async=lambda _request: timed_out_future,
    )

    timed_out = _manager(
        timed_out_client).save_pbstream_and_pgm('/maps/myfloor3')

    assert timed_out['code'] == -1
    assert timed_out['error_code'] == 'map_save_timeout'

    response = types.SimpleNamespace(status=types.SimpleNamespace(
        code=7,
        message='final optimization failed',
    ))
    failed_future = types.SimpleNamespace(
        done=lambda: True,
        result=lambda: response,
    )
    failed_client = types.SimpleNamespace(
        wait_for_service=lambda timeout_sec: True,
        call_async=lambda _request: failed_future,
    )

    failed = _manager(
        failed_client).save_pbstream_and_pgm('/maps/myfloor3')

    assert failed['code'] == 7
    assert failed['error_code'] == 'map_save_failed'
    assert failed['message'] == 'final optimization failed'
