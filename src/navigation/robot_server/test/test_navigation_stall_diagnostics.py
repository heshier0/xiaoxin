import ast
import math
import threading
from types import SimpleNamespace
from pathlib import Path


SOURCE = Path(__file__).resolve().parents[1] / "robot_server/navigation_task_manager.py"


def test_stall_timer_resets_on_translation_or_turn():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    function = next(
        node for node in tree.body
        if isinstance(node, ast.FunctionDef) and node.name == "navigation_stall_elapsed")
    scope = {"math": math}
    exec(compile(ast.Module(body=[function], type_ignores=[]), str(SOURCE), "exec"), scope)
    update = scope["navigation_stall_elapsed"]

    start = (4.4, -11.58, -0.73)
    assert update(start, 0.0, (4.41, -11.57, -0.72), 20.0) == (start, 0.0, 20.0)
    assert update(start, 0.0, (4.49, -11.58, -0.73), 20.0) == (
        (4.49, -11.58, -0.73), 20.0, 0.0)
    assert update(start, 0.0, (4.4, -11.58, -0.40), 20.0) == (
        (4.4, -11.58, -0.40), 20.0, 0.0)



def test_diagnostic_bag_survives_task_end_until_its_timer():
    server_file = SOURCE.with_name("http_server.py")
    tree = ast.parse(server_file.read_text(encoding="utf-8"))
    server_class = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == "NavigationServer")
    method = next(
        node for node in server_class.body
        if isinstance(node, ast.FunctionDef) and node.name == "_stop_bag_record")

    signals = []
    process = SimpleNamespace(pid=42, wait=lambda timeout: signals.append(("wait", timeout)))
    timer = SimpleNamespace(cancel=lambda: signals.append(("cancel", None)))
    server = SimpleNamespace(
        _bag_lock=threading.Lock(), bag_process=process,
        _bag_timer=timer, _bag_path="/tmp/bag_diag_test")
    scope = {
        "os": SimpleNamespace(getpgid=lambda pid: pid,
                              killpg=lambda pid, sig: signals.append(("kill", sig))),
        "signal": SimpleNamespace(SIGINT=2, SIGKILL=9),
        "logger": SimpleNamespace(info=lambda *_: None, error=lambda *_: None),
    }
    exec(compile(ast.Module(body=[method], type_ignores=[]),
                 str(server_file), "exec"), scope)
    stop = scope["_stop_bag_record"]

    stop(server)
    assert server.bag_process is process
    assert signals == []

    stop(server, expected_process=process)
    assert server.bag_process is None
    assert signals == [("cancel", None), ("kill", 2), ("wait", 5.0)]
