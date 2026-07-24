import ast
from pathlib import Path
import threading
import types


HTTP_SERVER = (
    Path(__file__).resolve().parents[1] / 'robot_server' / 'http_server.py'
)


def _load_method(name):
    tree = ast.parse(HTTP_SERVER.read_text(encoding='utf-8'))
    server_class = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == 'NavigationServer'
    )
    method = next(
        node for node in server_class.body
        if isinstance(node, ast.FunctionDef) and node.name == name
    )
    namespace = {'logger': type('Logger', (), {'warning': lambda *_args: None})()}
    exec(compile(ast.Module(body=[method], type_ignores=[]),
                 str(HTTP_SERVER), 'exec'), namespace)
    return namespace[name]


def test_background_recovery_does_not_require_current_pose_poll():
    server = type('Server', (), {})()
    server._navigation_localization_ready = threading.Event()
    calls = []

    def recover(context):
        calls.append(context)
        server._navigation_localization_ready.set()

    server._try_recover_startup_localization_ready = recover
    monitor = types.MethodType(
        _load_method('_startup_localization_recovery_loop'), server)
    monitor()

    assert calls == ['background startup recovery']
