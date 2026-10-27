import ast
import math
import json
import threading
import time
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


def test_server_adapter_only_forwards_lifecycle_to_recorder():
    server_file = SOURCE.with_name("http_server.py")
    tree = ast.parse(server_file.read_text(encoding="utf-8"))
    server_class = next(node for node in tree.body
                        if isinstance(node, ast.ClassDef) and node.name == "NavigationServer")
    methods = [node for node in server_class.body
               if isinstance(node, ast.FunctionDef) and node.name in
               ("_start_bag_record", "_stop_bag_record")]
    events = []
    context = {"task_id": "task-1", "task_point_name": "tag_9", "status": "RUNNING"}
    recorder = SimpleNamespace(
        start=lambda *args, **kwargs: events.append(("start", args, kwargs)) or "bag",
        result=lambda *args: events.append(("result", args)),
        stop=lambda *args: events.append(("stop", args)))
    server = SimpleNamespace(
        _bag_recorder=recorder,
        task_manager=SimpleNamespace(get_task_result=lambda: context))
    scope = {'NAVIGATION_BUILD_ID': 'test-build'}
    exec(compile(ast.Module(body=methods, type_ignores=[]), str(server_file), "exec"), scope)
    assert scope["_start_bag_record"](server, "nav_single") == "bag"
    scope["_start_bag_record"](server, "stall", diagnostic=True)
    context["status"] = "INTERRUPTED"
    scope["_stop_bag_record"](server)
    assert events[0][0] == "start"
    assert events[2][1][0] == "FAILED"
    assert events[3][1][0] == "INTERRUPTED"
    assert events[4][0] == "stop"


def test_alarm_adapter_forwards_only_valid_charge_contact():
    server_file = SOURCE.with_name('http_server.py')
    tree = ast.parse(server_file.read_text(encoding='utf-8'))
    function = next(node for node in ast.walk(tree)
                    if isinstance(node, ast.FunctionDef) and node.name == '_alarm_state_callback')
    calls = []
    server = SimpleNamespace(
        _bag_recorder=SimpleNamespace(charge=lambda active: calls.append(active),
                                      emergency=lambda *_: None),
        task_manager=SimpleNamespace(emergency_stop=lambda: None),
        _charge_signal_lock=threading.Lock(),
        _charge_signal_active=None,
        _charge_signal_time=0.0,
        _dock_departure_pending=False)
    scope = {'json': json, 'time': time,
             'logger': SimpleNamespace(warning=lambda *_: None)}
    exec(compile(ast.Module(body=[function], type_ignores=[]), str(server_file), 'exec'), scope)
    for value in (0, 1, -1, 2, 'invalid'):
        scope['_alarm_state_callback'](server, SimpleNamespace(
            data=json.dumps({'charge_state': {'value': value}})))
    assert calls == [True, False]
    assert server._dock_departure_pending


def test_bumpers_interrupt_navigation_as_emergency_stop():
    server_file = SOURCE.with_name('http_server.py')
    tree = ast.parse(server_file.read_text(encoding='utf-8'))
    function = next(node for node in ast.walk(tree)
                    if isinstance(node, ast.FunctionDef) and node.name == '_alarm_state_callback')
    interrupted = []
    server = SimpleNamespace(
        _bag_recorder=SimpleNamespace(emergency=lambda *_: None),
        task_manager=SimpleNamespace(emergency_stop=lambda: interrupted.append(True)))
    scope = {'json': json}
    exec(compile(ast.Module(body=[function], type_ignores=[]), str(server_file), 'exec'), scope)
    for key in ('front_collision', 'back_collision', 'urgent_stop'):
        scope['_alarm_state_callback'](server, SimpleNamespace(
            data=json.dumps({key: {'value': 0}})))
    assert len(interrupted) == 3
