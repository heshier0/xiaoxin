import ast
import json
import sqlite3
import threading
import time
from contextlib import contextmanager
from pathlib import Path
from types import SimpleNamespace

import pytest


SOURCE = Path(__file__).with_name("yanglao2025_task_20260129.py")


def image_subscriber_class():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    class_node = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == "ImageSubscriber")
    scope = {
        "threading": threading,
        "time": time,
        "Empty": SimpleNamespace(Request=lambda: object()),
        "logger": SimpleNamespace(
            info=lambda *_: None, warning=lambda *_: None, error=lambda *_: None),
    }
    exec(compile(ast.Module(body=[class_node], type_ignores=[]), str(SOURCE), "exec"), scope)
    return scope["ImageSubscriber"]


def test_image_subscriber_waits_for_a_frame_after_each_capture_request():
    subscriber = image_subscriber_class()()
    subscriber.first_image_received = True
    subscriber._image_callback(SimpleNamespace(data=b"old-frame"))
    result = []

    capture = threading.Thread(
        target=lambda: result.append(subscriber.get_latest_image(timeout_sec=0.5)))
    capture.start()
    time.sleep(0.05)
    assert capture.is_alive()

    subscriber._image_callback(SimpleNamespace(data=b"new-frame"))
    capture.join(timeout=1.0)

    assert result == [b"new-frame"]


def test_image_subscriber_rejects_cached_frame_when_camera_stops():
    subscriber = image_subscriber_class()()
    subscriber.latest_image_data = b"cached-frame"
    subscriber.latest_image_received_at = time.monotonic() - 60.0

    assert subscriber.get_latest_image(timeout_sec=0.05) is None


def test_image_subscriber_resets_upper_camera_and_waits_for_recovered_frame():
    subscriber = image_subscriber_class()()
    subscriber.RECOVERY_TRIGGER_SEC = 0.01
    subscriber.RECOVERY_COOLDOWN_SEC = 0.0
    subscriber.first_image_received = True
    reset_calls = []

    class Future:
        @staticmethod
        def done():
            return True

        @staticmethod
        def exception():
            return None

    class Client:
        @staticmethod
        def wait_for_service(timeout_sec):
            return timeout_sec == 1.0

        @staticmethod
        def call_async(_request):
            reset_calls.append(True)
            threading.Timer(
                0.02,
                lambda: subscriber._image_callback(
                    SimpleNamespace(data=b"recovered-frame"))).start()
            return Future()

    subscriber.camera_reset_client = Client()

    assert subscriber.get_latest_image(timeout_sec=0.5) == b"recovered-frame"
    assert reset_calls == [True]
    assert subscriber.recovery_attempts == 0


def test_image_subscriber_limits_consecutive_hardware_resets():
    subscriber = image_subscriber_class()()
    subscriber.RECOVERY_COOLDOWN_SEC = 0.0
    reset_calls = []

    class Future:
        @staticmethod
        def done():
            return True

        @staticmethod
        def exception():
            return None

    subscriber.camera_reset_client = SimpleNamespace(
        wait_for_service=lambda timeout_sec: True,
        call_async=lambda _request: reset_calls.append(True) or Future())

    assert subscriber._request_camera_recovery()
    assert subscriber._request_camera_recovery()
    assert not subscriber._request_camera_recovery()
    assert len(reset_calls) == 2


def test_image_subscriber_watchdog_recovers_camera_without_photo_request():
    subscriber = image_subscriber_class()()
    subscriber.RECOVERY_STARTUP_GRACE_SEC = 0.0
    subscriber.RECOVERY_WATCHDOG_POLL_SEC = 0.01
    reset_calls = []

    class Future:
        @staticmethod
        def done():
            return True

        @staticmethod
        def exception():
            return None

    subscriber.camera_reset_client = SimpleNamespace(
        wait_for_service=lambda timeout_sec: True,
        call_async=lambda _request: reset_calls.append(True) or Future())
    subscriber.running = True
    watchdog = threading.Thread(target=subscriber._camera_recovery_watchdog)
    watchdog.start()
    deadline = time.monotonic() + 0.5
    while not reset_calls and time.monotonic() < deadline:
        time.sleep(0.01)
    subscriber.running = False
    watchdog.join(timeout=1.0)

    assert reset_calls == [True]


@pytest.fixture(autouse=True)
def dispatch_database(tmp_path, monkeypatch):
    monkeypatch.setitem(globals(), 'TEST_DB_PATH', tmp_path / 'dispatch.sqlite3')


@pytest.mark.parametrize("cloud_result", [
    "dns_error", "timeout", "http_error", "business_error", "success"])
@pytest.mark.parametrize("interval_time", [5, "12", None, 0])
def test_dispatch_continues_actions_and_queue_regardless_of_cloud_result(tmp_path, cloud_result, interval_time):
    scope, events, photo_threads, lock, points = dispatch_harness(tmp_path, cloud_result)
    scope['dispatch_robot_tasks'](points, 'task-1', interval_time)
    assert photo_threads[0]['args'] == ('task-1', 'robot-1', 12 if interval_time == '12' else 5)
    assert [name for name, _ in events] == [
        'cloud', 'navigate', 'cloud', 'robot', 'photo',
        'navigate', 'cloud', 'robot', 'photo', 'home']
    assert [payload['task_point_name'] for name, payload in events if name == 'navigate'] == ['tag_11', 'tag_12']
    assert [payload for name, payload in events if name == 'photo'] == [21007, 21008]
    assert not lock.locked()


def test_head_position_equal_to_initial_skips_motion_and_delay(tmp_path):
    scope, _, _, _, points = dispatch_harness(tmp_path)
    points[0]["exeAction"][0].update({"x": 100, "y": 100})
    points[:] = points[:1]
    published_positions = []
    sleep_times = []
    log_messages = []
    scope["publish_head_position"] = lambda *position: published_positions.append(position) or True
    scope["time"] = SimpleNamespace(sleep=sleep_times.append, time=lambda: 100)
    scope["logger"] = SimpleNamespace(
        info=lambda message, *_: log_messages.append(message),
        warning=lambda *_: None, error=lambda *_: None, exception=lambda *_: None)

    scope["dispatch_robot_tasks"](points, "task-1", 5)

    assert published_positions == []
    assert sleep_times == [1]
    assert any("头部目标位置与初始位置一致" in message for message in log_messages)


def dispatch_harness(tmp_path, cloud_result='success', results=None, ack_ok=True):
    import json
    import threading
    import uuid

    scope, _ = reporting_functions()
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    functions = [node for node in tree.body if isinstance(node, ast.FunctionDef)
                 and node.name in {"dispatch_robot_tasks", "point_requires_goal_yaw",
                                   "should_skip_failed_point", "submit_navigation_request",
                                   "normalize_photo_interval", "navigation_failure_recoverable",
                                   "execute_navigation_point", "_execute_navigation_point_once", "navigation_failure_waits_for_data", "navigation_failure_skippable", "navigation_failure_revisitable", "acknowledge_navigation_result", "dispatch_store", "dispatch_mission"}]
    events = []
    photo_threads = []
    lock = threading.Lock()
    robot_json = tmp_path / "robot.json"
    robot_json.write_text('{"jsonFileName": "map.json"}', encoding="utf-8")

    def post(url, **kwargs):
        events.append((url, kwargs["json"]))
        if url == "cloud":
            assert kwargs["timeout"] == 5
            if cloud_result == "dns_error":
                raise ConnectionError("Temporary failure in name resolution")
            if cloud_result == "timeout":
                raise TimeoutError("Cloud response timed out")
            return SimpleNamespace(
                status_code=503 if cloud_result == "http_error" else 200,
                text=cloud_result,
                json=lambda: {"code": 500 if cloud_result == "business_error" else 200,
                              "success": cloud_result == "success"})
        return SimpleNamespace(status_code=503 if url == "robot" and not ack_ok else 200,
                               json=lambda: {"status": "success"})

    def get(url, **kwargs):
        return SimpleNamespace(status_code=200, json=lambda: {
            "state": "IDLE", "is_busy": False, "nav_task_active": False,
            "status": "success"})

    scope.update({
        "requests": SimpleNamespace(post=post, get=get, RequestException=ConnectionError),
        "json": json, "uuid": uuid,
        "time": SimpleNamespace(sleep=lambda _: None, time=lambda: 100, monotonic=lambda: 100),
        # 后台抓图不参与本测试，避免启动实际线程。
        "threading": SimpleNamespace(Thread=lambda **kwargs:
                                     photo_threads.append(kwargs) or SimpleNamespace(start=lambda: None)),
        "current_task_event": threading.Event(), "upload_photo_event": threading.Event(),
        "return_home_requested": threading.Event(),
        "get_home_pose_from_json": lambda _: {'x': 0, 'y': 0, 'theta': 0},
        "wait_navigation_ready": lambda _, **__: True,
        "query_robot_nav_state": lambda: {"state": "IDLE"},
        "TASK_DISPATCH_LOCK": lock,
        "ROBOT_NAV_STATE_URL": "nav_state", "ROBOT_DEPTH_STATUS_URL": "depth_status",
        "ROBOT_NAV_URL": "navigate", "ROBOT_JSON_PATH": robot_json,
        "NAVIGATION_POINT_MAX_ATTEMPTS": 3,
        "RETURN_HOME_MAX_ATTEMPTS": 3, "RETURN_HOME_MAX_DURATION_SEC": 900,
        "get_robot_id": lambda: "robot-1", "periodic_upload_worker": lambda *_: None,
        "wait_robot_arrive": lambda attempt_id: {"attempt_id": attempt_id,
                                                "status": "SUCCEEDED",
                                                **(results.pop(0) if results else {})},
        "take_and_upload_photo": lambda action_id, _: events.append(("photo", action_id)),
        "publish_head_position": lambda *_: True,
        "GlobalConfig": SimpleNamespace(v_total_travel=100, h_total_travel=100),
        "go_home_for_charging": lambda *args, **kwargs:
            events.append(("home", {**kwargs, 'lock_held': lock.locked()})),
    })
    exec(compile(ast.Module(body=functions, type_ignores=[]), str(SOURCE), "exec"), scope)
    points = [{"pointName": name, "x": idx, "y": 0, "theta": 0,
               "exeAction": [{"action": 1, "actionId": action_id}]}
              for idx, (name, action_id) in enumerate(
                  [("tag_11", 21007), ("tag_12", 21008)], start=1)]

    return scope, events, photo_threads, lock, points


def reporting_functions():
    names = {"cloud_response_success", "update_task_state", "report_pending_task_result",
             "retry_pending_task_results", "dispatch_store", "send_pending_task_updates",
             "navigation_result_consumed", "acknowledge_navigation_result"}
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    functions = [node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name in names]
    calls = []

    def post(url, **kwargs):
        calls.append((url, kwargs))
        return SimpleNamespace(status_code=200, text='{"code":200,"success":true}',
                               json=lambda: {"code": 200, "success": True})

    scope = {
        "requests": SimpleNamespace(post=post, RequestException=ConnectionError),
        "DISPATCH_DB_PATH": TEST_DB_PATH, 'sqlite3': sqlite3, 'contextmanager': contextmanager,
        'TASK_REPORT_LOCK': threading.RLock(), 'json': json,
        "logger": SimpleNamespace(info=lambda *_: None, warning=lambda *_: None,
                                  error=lambda *_: None, exception=lambda *_: None),
        "UPDATE_TASK_STATE_URL": "cloud",
        "ROBOT_ACK_TASK_RESULT_URL": "robot",
        "TASK_STATUS_FAILED": 4,
    }
    exec(compile(ast.Module(body=functions, type_ignores=[]), str(SOURCE), "exec"), scope)
    return scope, calls


def test_upgrade_download_is_atomic_and_removes_partial_file(tmp_path):
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    function = next(node for node in tree.body if isinstance(node, ast.FunctionDef)
                    and node.name == "download_upgrade_package")
    target_dir = tmp_path / "upgraded"

    class Response:
        def __enter__(self):
            return self

        def __exit__(self, *_):
            return False

        def raise_for_status(self):
            pass

        def iter_content(self, chunk_size):
            assert chunk_size == 64 * 1024
            return iter((b"firm", b"ware"))

    scope = {
        "secure_filename": lambda value: value,
        "requests": SimpleNamespace(get=lambda *args, **kwargs: Response()),
        "UPGRADED_DIR": target_dir, "MAX_UPGRADE_FILE_SIZE": 1024,
        "uuid": SimpleNamespace(uuid4=lambda: SimpleNamespace(hex="test")),
        "os": __import__("os"),
        "logger": SimpleNamespace(info=lambda *_: None),
    }
    exec(compile(ast.Module(body=[function], type_ignores=[]), str(SOURCE), "exec"), scope)
    result = scope["download_upgrade_package"]("https://server/fw.bin", "Y25_cp.bin")
    assert result.read_bytes() == b"firmware"
    assert not list(target_dir.glob("*.part"))


def test_upgrade_bridge_correlates_status_and_blocks_parallel_requests():
    from datetime import datetime

    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    bridge_class = next(node for node in tree.body if isinstance(node, ast.ClassDef)
                        and node.name == "UpgradeBridge")

    class Publisher:
        def __init__(self):
            self.messages = []

        def publish(self, message):
            self.messages.append(message.data)

    class Node:
        def __init__(self, _name):
            pass

        def create_publisher(self, *_args):
            return Publisher()

        def create_subscription(self, *_args):
            return object()

    class String:
        def __init__(self):
            self.data = ""

    scope = {
        "Node": Node, "String": String, "threading": threading,
        "json": json, "datetime": datetime,
        "UPGRADE_TERMINAL_STATES": {"REJECTED", "TRANSFER_COMPLETED", "FAILED"},
        "logger": SimpleNamespace(info=lambda *_: None, warning=lambda *_: None,
                                  error=lambda *_: None),
    }
    exec(compile(ast.Module(body=[bridge_class], type_ignores=[]), str(SOURCE), "exec"), scope)
    bridge = scope["UpgradeBridge"]()
    payload = {"requestId": "job-1", "file": "Y17_l_cp.bin", "version": "v1",
               "url": "/home/user/upgraded"}

    assert bridge.submit(payload)["state"] == "REQUESTED"
    assert json.loads(bridge.publisher.messages[0]) == payload
    with pytest.raises(RuntimeError):
        bridge.submit({**payload, "requestId": "job-2"})

    status = String()
    status.data = json.dumps({"requestId": "job-1", "state": "HTTP_DOWNLOADING",
                              "percent": 42})
    bridge.status_callback(status)
    assert bridge.get_status("job-1")["percent"] == 42
    terminal = String()
    terminal.data = json.dumps({"requestId": "job-1", "state": "TRANSFER_COMPLETED"})
    bridge.status_callback(terminal)
    assert bridge.can_accept()


def test_recovered_point_arrival_reports_name_without_finishing_task():
    scope, calls = reporting_functions()
    result = {"task_id": "task-1", "attempt_id": "attempt-1", "task_kind": "NAVIGATION",
              "task_point_index": 2, "task_point_name": "tag_6", "status": "SUCCEEDED",
              "acknowledged": False}

    assert scope["report_pending_task_result"]({"task_result": result})
    assert calls[0] == ("cloud", {"json": {"taskId": "task-1", "taskStatus": 1,
                                           "taskPointIndex": 2, "pointName": "tag_6"},
                                  "timeout": 5})
    assert calls[1] == ("robot", {"json": {"attempt_id": "attempt-1"}, "timeout": 10})


def test_archived_result_reports_while_new_navigation_is_running():
    scope, calls = reporting_functions()
    old = {
        "task_id": "old-task", "attempt_id": "old-attempt",
        "task_kind": "NAVIGATION", "task_point_index": 18,
        "task_point_name": "tag_14", "status": "SUCCEEDED",
        "acknowledged": False,
    }
    nav_state = {
        "task_result": {"status": "RUNNING", "attempt_id": "new-attempt"},
        "pending_task_results": [old],
    }

    assert scope["report_pending_task_result"](nav_state)
    assert calls[0][1]["json"]["taskId"] == "old-task"
    assert calls[1][1]["json"] == {"attempt_id": "old-attempt"}


def test_recovered_partial_return_home_does_not_report_full_success():
    scope, calls = reporting_functions()
    result = {
        "task_id": "task-3", "attempt_id": "home-attempt",
        "task_kind": "RETURN_HOME", "status": "SUCCEEDED",
        "partial_failure": {
            "reason_code": "PARTIAL_INSPECTION",
            "reason": "Skipped optional points: tag_4",
        },
        "acknowledged": False,
    }

    assert scope["report_pending_task_result"]({"task_result": result})
    payload = calls[0][1]["json"]
    assert payload["taskStatus"] == 4
    assert payload["failureCode"] == "PARTIAL_INSPECTION"
    assert calls[1][1]["json"] == {"attempt_id": "home-attempt"}


def test_recovered_failed_return_home_reports_reason_and_no_point():
    scope, calls = reporting_functions()
    result = {"task_id": "task-2", "attempt_id": "attempt-2", "task_kind": "RETURN_HOME",
              "status": "FAILED", "reason_code": "DOCK_ARUCO_SEARCH_TIMEOUT",
              "reason": "Charging dock marker was not found before the search timeout.",
              "acknowledged": False}

    assert scope["report_pending_task_result"]({"task_result": result})
    payload = calls[0][1]["json"]
    assert payload["taskStatus"] == 4
    assert payload["failureCode"] == "DOCK_ARUCO_SEARCH_TIMEOUT"
    assert "marker was not found" in payload["failureReason"]
    assert "pointName" not in payload


def test_cloud_response_requires_successful_business_code():
    scope, _ = reporting_functions()
    response = SimpleNamespace(status_code=200, json=lambda: {"code": 500, "success": True})
    assert not scope["cloud_response_success"](response)


def test_pending_without_attempt_id_is_skipped_and_not_posted():
    scope, calls = reporting_functions()
    blocked = {
        "status": "INTERRUPTED", "attempt_id": None, "task_id": None,
        "acknowledged": False, "reason_code": "PROCESS_RESTARTED",
        "task_kind": "RETURN_HOME",
    }
    real = {
        "task_id": "task-6", "attempt_id": "attempt-6", "task_kind": "NAVIGATION",
        "status": "INTERRUPTED", "acknowledged": False,
        "reason_code": "PROCESS_RESTARTED",
    }

    assert not scope["report_pending_task_result"]({
        "pending_task_results": [blocked],
        "task_result": {"status": "SUCCEEDED", "acknowledged": True, "attempt_id": "done"},
    })
    assert calls == []
    assert scope["report_pending_task_result"]({
        "pending_task_results": [blocked, real],
        "task_result": {"status": "SUCCEEDED", "acknowledged": True, "attempt_id": "done"},
    })
    assert calls[-1] == ("robot", {"json": {"attempt_id": "attempt-6"}, "timeout": 10})
    assert all(call[1]["json"].get("attempt_id") for call in calls if call[0] == "robot")
    assert scope["acknowledge_navigation_result"](None) is False
    assert calls[-1][1]["json"]["attempt_id"] == "attempt-6"


def test_recovery_stops_when_latest_result_is_already_acknowledged():
    scope, calls = reporting_functions()
    queries = []
    scope["query_robot_nav_state"] = lambda: queries.append(1) or {
        "task_result": {"status": "SUCCEEDED", "acknowledged": True}}
    scope["time"] = SimpleNamespace(sleep=lambda _: None)

    scope["retry_pending_task_results"]()
    assert len(queries) == 1
    assert calls == []


def test_status_summary_keeps_current_state_separate_from_latest_failure():
    import json

    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    function = next(node for node in tree.body if isinstance(node, ast.FunctionDef)
                    and node.name == "query_robot_nav_state")
    nav_state = {
        "state": "IDLE", "is_busy": False, "nav_task_active": False,
        "docking_status": "FAILED", "charge_signal_active": False,
        "navigation": {"phase": "idle"},
        "task_result": {"task_kind": "RETURN_HOME", "status": "FAILED",
                        "reason_code": "DOCK_ARUCO_SEARCH_TIMEOUT",
                        "reason": "Charging dock marker was not found.",
                        "acknowledged": True},
    }
    messages = []
    scope = {
        "requests": SimpleNamespace(get=lambda *_args, **_kwargs: SimpleNamespace(
            status_code=200, json=lambda: nav_state)),
        "logger": SimpleNamespace(info=lambda message, *args: messages.append((message, args))),
        "json": json,
        "ROBOT_NAV_STATE_URL": "robot",
    }
    exec(compile(ast.Module(body=[function], type_ignores=[]), str(SOURCE), "exec"), scope)

    assert scope["query_robot_nav_state"]() == nav_state
    summary = json.loads(messages[-1][1][0])
    assert summary["current"]["state"] == "IDLE"
    assert summary["current"]["docking_status"] == "FAILED"
    assert summary["latest_task_result"]["status"] == "FAILED"
    assert summary["latest_task_result"]["reason_code"] == "DOCK_ARUCO_SEARCH_TIMEOUT"


def test_goal_yaw_required_only_for_action_or_explicit_request():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    function = next(
        node for node in tree.body
        if isinstance(node, ast.FunctionDef) and
        node.name == "point_requires_goal_yaw")
    scope = {}
    exec(compile(ast.Module(body=[function], type_ignores=[]),
                 str(SOURCE), "exec"), scope)
    required = scope["point_requires_goal_yaw"]

    assert not required({"pointName": "tag_4", "exeAction": []})
    assert required({"pointName": "camera", "exeAction": [{"action": 1}]})
    assert required({"exeAction": [], "requireGoalYaw": True})
    assert not required({"exeAction": [{"action": 1}], "requireGoalYaw": False})


def test_known_failures_are_optional_by_default_but_safety_stops_are_not():
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    functions = [node for node in tree.body if isinstance(node, ast.FunctionDef) and
                 node.name in {'should_skip_failed_point', 'navigation_failure_recoverable',
                               'navigation_failure_skippable', 'navigation_failure_revisitable'}]
    scope = {}
    exec(compile(ast.Module(body=functions, type_ignores=[]), str(SOURCE), 'exec'), scope)
    skip = scope['should_skip_failed_point']
    for code in ('PERSISTENT_OBSTACLE', 'GOAL_UNREACHABLE'):
        result = {'status': 'FAILED', 'reason_code': code}
        assert skip({}, result)
        assert skip({'allowSkip': True}, result)
        assert not skip({'allowSkip': False}, result)
        assert scope['navigation_failure_revisitable'](result)
    exhausted = {'status': 'FAILED', 'reason_code': 'POINT_RETRY_EXHAUSTED'}
    assert skip({}, exhausted)
    assert not scope['navigation_failure_revisitable'](exhausted)
    for code in ('EMERGENCY_STOP', 'UNRECOGNIZED_FAULT', 'NAV2_DATA_UNAVAILABLE', 'RECOVERY_EXHAUSTED', 'FINALIZE_NAVIGATION_FAILED', None):
        assert not skip({'allowSkip': True}, {'status': 'FAILED', 'reason_code': code})
    assert not skip({}, {'status': 'CANCELED', 'reason_code': 'TASK_CANCELED'})


@pytest.mark.parametrize('code', ['RECOVERY_EXHAUSTED', 'PLANNER_TIMEOUT',
                                  'NAVIGATION_HEALTH_UNAVAILABLE', 'FINALIZE_NO_PROGRESS',
                                  'FINALIZE_NAVIGATION_FAILED', 'FINALIZE_ERROR'])
@pytest.mark.parametrize('allow_skip', [None, True])
def test_system_failure_retries_current_point_before_next_point(tmp_path, code, allow_skip):
    scope, events, _, lock, points = dispatch_harness(
        tmp_path, results=[{'status': 'FAILED', 'reason_code': code}])
    if allow_skip is not None:
        points[0]['allowSkip'] = allow_skip
    scope['dispatch_robot_tasks'](points, 'task-1')
    assert [p['task_point_name'] for name, p in events if name == 'navigate'] == ['tag_11', 'tag_11', 'tag_12']
    assert [p for name, p in events if name == 'photo'] == [21007, 21008]
    home = [p for name, p in events if name == 'home']
    assert home[0]['skipped_points'] == []
    assert home[0]['lock_held'] is True
    assert not lock.locked()


def test_customer_22_point_route_retries_precision_and_really_returns_home(tmp_path):
    results = ([{'status': 'SUCCEEDED'}] * 8 +
               [{'status': 'FAILED', 'reason_code': 'FINALIZE_NAVIGATION_FAILED'}] +
               [{'status': 'SUCCEEDED'}] * 15)
    scope, events, _, lock, _ = dispatch_harness(tmp_path, results=results)
    points = [{'pointName': f'point_{i}', 'x': i, 'y': 0, 'theta': 0,
               'allowSkip': True, 'exeAction': [{'action': 1, 'actionId': i}]}
              for i in range(1, 23)]
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    function = next(n for n in tree.body if isinstance(n, ast.FunctionDef)
                    and n.name == 'go_home_for_charging')
    scope['ROBOT_GO_HOME_URL'] = 'home'
    scope['query_robot_nav_state'] = lambda: {'state': 'IDLE'}
    wait = scope['wait_robot_arrive']
    scope['wait_robot_arrive'] = lambda attempt, **kw: wait(attempt)
    exec(compile(ast.Module(body=[function], type_ignores=[]), str(SOURCE), 'exec'), scope)
    scope['dispatch_robot_tasks'](points, 'customer-task')
    assert len([p for name, p in events if name == 'navigate']) == 23
    assert [p for name, p in events if name == 'photo'] == list(range(1, 23))
    homes = [p for name, p in events if name == 'home']
    assert len(homes) == 1
    assert homes[0]['task_id'] == 'customer-task'
    assert homes[0]['partial_failure'] is None
    assert scope['dispatch_mission']() is None
    assert not lock.locked()
    assert [p for name, p in events if name == 'cloud'][-1]['taskStatus'] == 2


def test_all_navigation_and_docking_failure_codes_have_an_explicit_policy():
    scope, _ = service_functions('navigation_failure_recoverable')
    tree = ast.parse((SOURCE.parents[2] / 'src/navigation/robot_server/robot_server/navigation_task_manager.py').read_text())
    emitted = set()
    for node in ast.walk(tree):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                and node.func.attr == '_set_navigation_failure' and node.args
                and isinstance(node.args[0], ast.Constant)):
            emitted.add(node.args[0].value)
        if (isinstance(node, ast.Assign) and isinstance(node.value, ast.Tuple)
                and any(isinstance(t, ast.Attribute) and t.attr == '_go_home_failure' for t in node.targets)
                and isinstance(node.value.elts[0], ast.Constant)):
            emitted.add(node.value.elts[0].value)
    # 离桩失败与启动校验拒绝不能靠更换点位解决，必须保留保护状态。
    protected = {'LEAVE_CHARGER_FAILED', 'DOCKING_START_FAILED', 'DOCK_LASER_FALLBACK_FAILED',
                 'EMERGENCY_STOP'}
    assert emitted >= protected | {'FINALIZE_NAVIGATION_FAILED', 'DOCKING_TIMEOUT'}
    for code in emitted:
        assert scope['navigation_failure_recoverable']({'status': 'FAILED', 'reason_code': code}) == (code not in protected), code


@pytest.mark.parametrize('code', ['PERSISTENT_OBSTACLE', 'GOAL_UNREACHABLE'])
def test_required_point_failure_returns_home_without_continuing(tmp_path, code):
    scope, events, _, lock, points = dispatch_harness(
        tmp_path, results=[{'status': 'FAILED', 'reason_code': code}])
    points[0]['allowSkip'] = False
    scope['dispatch_robot_tasks'](points, 'task-1')
    assert len([1 for name, _ in events if name == 'navigate']) == 1
    assert any(name == 'home' for name, _ in events)
    assert not lock.locked()


@pytest.mark.parametrize('reason', ['EMERGENCY_STOP', 'UNRECOGNIZED_FAULT'])
def test_unsafe_failure_does_not_dispatch_or_return_home(tmp_path, reason):
    scope, events, _, lock, points = dispatch_harness(
        tmp_path, results=[{'status': 'FAILED', 'reason_code': reason}])
    scope['dispatch_robot_tasks'](points, 'task-1')
    assert len([1 for name, _ in events if name == 'navigate']) == 1
    assert not any(name == 'home' for name, _ in events)
    assert not lock.locked()


def test_failed_health_gate_keeps_protective_stop(tmp_path):
    scope, events, _, _, points = dispatch_harness(
        tmp_path, results=[{'status': 'FAILED', 'reason_code': 'PERSISTENT_OBSTACLE'}])
    scope['wait_navigation_ready'] = lambda _: False
    scope['dispatch_robot_tasks'](points, 'task-1')
    assert len([1 for name, _ in events if name == 'navigate']) == 1
    assert not any(name == 'home' for name, _ in events)


def test_ack_failure_does_not_abandon_mission(tmp_path):
    scope, events, _, _, points = dispatch_harness(tmp_path, ack_ok=False)
    scope['dispatch_robot_tasks'](points, 'task-1')
    assert len([1 for name, _ in events if name == 'navigate']) == 2
    assert any(name == 'home' for name, _ in events)


def test_missing_home_pose_prevents_departure_and_empty_task_releases_lock(tmp_path):
    scope, events, _, lock, points = dispatch_harness(tmp_path)
    scope['get_home_pose_from_json'] = lambda _: None
    scope['dispatch_robot_tasks'](points, 'task-1')
    assert not any(name == 'navigate' for name, _ in events)
    scope['dispatch_robot_tasks']([], 'task-2')
    assert not lock.locked()


def submission_scope(post, get=None):
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    function = next(n for n in tree.body if isinstance(n, ast.FunctionDef)
                    and n.name == 'submit_navigation_request')
    scope = {
        'requests': SimpleNamespace(post=post, get=get, RequestException=ConnectionError),
        'ROBOT_NAV_STATE_URL': 'nav_state', 'time': SimpleNamespace(sleep=lambda _: None),
        'ROBOT_CANCEL_NAV_URL': 'cancel',
        'logger': SimpleNamespace(error=lambda *a: None),
    }
    exec(compile(ast.Module(body=[function], type_ignores=[]), str(SOURCE), 'exec'), scope)
    return scope['submit_navigation_request']


def response(payload, status=200):
    return SimpleNamespace(status_code=status, json=lambda: payload)


def test_localization_temporary_rejection_retries_same_attempt():
    calls = []
    answers = iter([response({'retryable': True, 'error_code': 'localization_not_ready'}, 503),
                    response({'status': 'success', 'accepted': True})])

    def post(url, **kwargs):
        calls.append(kwargs['json'].copy())
        return next(answers)

    submit = submission_scope(post)
    assert submit('navigate', {'attempt_id': 'one'})['status'] == 'success'
    assert calls == [{'attempt_id': 'one'}, {'attempt_id': 'one'}]


@pytest.mark.parametrize('code', ['mapping_active', 'ATTEMPT_CONFLICT', 'invalid_pose'])
def test_permanent_rejection_does_not_retry(code):
    calls = []
    submit = submission_scope(lambda *a, **k: calls.append(k) or
                              response({'retryable': True, 'error_code': code}, 409))
    assert submit('navigate', {'attempt_id': 'one'})['error_code'] == code
    assert len(calls) == 1


def test_lost_response_queries_exact_attempt_and_does_not_send_again():
    posts, queries = [], []

    def post(*a, **k):
        posts.append(k)
        raise ConnectionError('Response lost after robot accepted')

    def get(*a, **k):
        queries.append(k)
        return response({'task_result': {'attempt_id': 'one', 'status': 'RUNNING'}})

    result = submission_scope(post, get)('navigate', {'attempt_id': 'one'})
    assert result['accepted'] is True
    assert len(posts) == 1
    assert queries == [{'params': {'attempt_id': 'one'}, 'timeout': 10}]


def test_unrelated_task_is_not_treated_as_acceptance_and_retries_are_bounded():
    posts = []

    def post(*a, **k):
        posts.append(k['json']['attempt_id'])
        raise ConnectionError('offline')

    get = lambda *a, **k: response({'task_result': {'attempt_id': 'other', 'status': 'RUNNING'}})
    result = submission_scope(post, get)('navigate', {'attempt_id': 'one'})
    assert result['error_code'] == 'NAVIGATION_SERVICE_UNAVAILABLE'
    assert posts == ['one'] * 5


def test_cancel_interrupts_localization_retry_before_resubmission():
    posts = []
    submit = submission_scope(lambda *a, **k: posts.append(k) or
                              response({'retryable': True, 'error_code': 'localization_not_ready'}, 503))
    cancel = SimpleNamespace(is_set=lambda: False, wait=lambda _: True)
    assert submit('navigate', {'attempt_id': 'one'}, cancel)['error_code'] == 'TASK_CANCELED'
    assert len(posts) == 2


def service_functions(*names):
    scope, calls = reporting_functions()
    scope['RETURN_HOME_CHANGE_CONFIRMATION'] = None
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    functions = [node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name in names]
    exec(compile(ast.Module(body=functions, type_ignores=[]), str(SOURCE), 'exec'), scope)
    return scope, calls


def test_ready_gate_requires_two_consecutive_current_checks():
    scope, _ = service_functions('wait_navigation_ready')
    clock = {'now': 0}
    checks = iter([False, True, False, True, True])
    scope['time'] = SimpleNamespace(monotonic=lambda: clock['now'])
    scope['query_robot_nav_state'] = lambda: {'navigation': {'continuation': {'ready': next(checks)}}}
    event = SimpleNamespace(is_set=lambda: False,
                            wait=lambda seconds: clock.update(now=clock['now'] + seconds))
    assert scope['wait_navigation_ready'](event, max_wait_time=10)
    assert clock['now'] == 4


@pytest.mark.parametrize('state', [{}, {'navigation': {'continuation': {'ready': False}}},
                                   {'task_result': {'reason_code': 'EMERGENCY_STOP'},
                                    'navigation': {'continuation': {'ready': True}}}])
def test_ready_gate_does_not_release_missing_health_or_emergency(state):
    scope, _ = service_functions('wait_navigation_ready')
    clock = {'now': 0}
    scope['time'] = SimpleNamespace(monotonic=lambda: clock['now'])
    scope['query_robot_nav_state'] = lambda: state
    event = SimpleNamespace(is_set=lambda: False,
                            wait=lambda seconds: clock.update(now=clock['now'] + seconds))
    assert not scope['wait_navigation_ready'](event, max_wait_time=3)


def test_cloud_outbox_preserves_terminal_result_and_supersedes_old_progress():
    scope, calls = reporting_functions()

    def offline(*args, **kwargs):
        raise ConnectionError('offline')

    scope['requests'].post = offline
    assert not scope['update_task_state']('task', 1, point={'task_point_index': 1})
    assert not scope['update_task_state']('task', 2)
    with scope['dispatch_store']() as db:
        rows = db.execute('SELECT payload FROM pending_reports').fetchall()
    assert [json.loads(row[0])['taskStatus'] for row in rows] == [2]
    scope['requests'].post = lambda url, **kwargs: calls.append((url, kwargs)) or SimpleNamespace(
        status_code=200, json=lambda: {'code': 200, 'success': True})
    assert scope['send_pending_task_updates']()
    assert [args['json']['taskStatus'] for _, args in calls] == [2]
    with scope['dispatch_store']() as db:
        assert db.execute('SELECT COUNT(*) FROM pending_reports').fetchone()[0] == 0


def test_consumed_failed_point_only_retries_ack_without_reporting_whole_task_failed():
    scope, calls = reporting_functions()
    with scope['dispatch_store']() as db:
        db.execute('INSERT INTO consumed_results VALUES (?)', ('point-1',))
    result = {'attempt_id': 'point-1', 'task_id': 'task', 'task_kind': 'NAVIGATION',
              'status': 'FAILED', 'reason_code': 'RECOVERY_EXHAUSTED', 'acknowledged': False}
    assert scope['report_pending_task_result']({'task_result': result})
    assert [url for url, _ in calls] == ['robot']
    assert not scope['navigation_result_consumed']('point-1')


def home_harness(results, ready=True):
    import uuid
    scope, calls = service_functions('go_home_for_charging', 'dispatch_mission',
                                      'resume_interrupted_dispatch', 'navigation_failure_recoverable',
                                      'return_home_environment')
    event = threading.Event()
    event.wait = lambda _: event.is_set()
    scope.update({'uuid': uuid, 'TASK_DISPATCH_LOCK': threading.Lock(),
                  'current_task_event': event, 'return_home_requested': threading.Event(),
                  'time': SimpleNamespace(time=lambda: 100, monotonic=lambda: 100, sleep=lambda _: None),
                  'RETURN_HOME_MAX_ATTEMPTS': 3, 'RETURN_HOME_MAX_DURATION_SEC': 900,
                  'wait_navigation_ready': lambda _, **__: ready and not event.is_set(),
                  'query_robot_nav_state': lambda: {'state': 'IDLE'},
                  'get_home_pose_from_json': lambda _: {'x': 0, 'y': 0, 'theta': 0},
                  'ROBOT_GO_HOME_URL': 'home', 'ROBOT_CANCEL_NAV_URL': 'cancel',
                  'wait_robot_arrive': lambda *args, **kwargs: results.pop(0)})
    scope['logger'].exception = lambda *_: None

    def submit(url, payload, cancel_event):
        calls.append((url, payload))
        assert scope['TASK_DISPATCH_LOCK'].locked()
        return {'status': 'success'}

    scope['submit_navigation_request'] = submit
    return scope, calls


@pytest.mark.parametrize('code', ['RETURN_HOME_NAVIGATION_FAILED', 'DOCKING_TIMEOUT',
                                 'DOCKING_FAILED', 'DOCKING_LOCALIZATION_FAILED',
                                 'DOCKING_CLIENT_UNAVAILABLE', 'DOCKING_CANCEL_FAILED',
                                 'RETURN_HOME_EXCEPTION'])
def test_return_home_retries_navigation_failure_without_global_cancel(code):
    scope, calls = home_harness([
        {'status': 'FAILED', 'reason_code': code},
        {'status': 'SUCCEEDED'}])
    assert scope['go_home_for_charging']('map.json', task_id='task', skipped_points=['tag_12'])
    homes = [payload for url, payload in calls if url == 'home']
    assert len(homes) == 2
    assert homes[0]['attempt_id'] != homes[1]['attempt_id']
    assert all(payload['partial_failure']['reason_code'] == 'PARTIAL_INSPECTION' for payload in homes)
    assert not any(url == 'cancel' for url, _ in calls)
    assert not scope['TASK_DISPATCH_LOCK'].locked()
    assert scope['dispatch_mission']() is None
    assert [args['json']['taskStatus'] for url, args in calls if url == 'cloud'] == [4]


@pytest.mark.parametrize('code', ['RETURN_HOME_NAVIGATION_FAILED', 'DOCKING_TIMEOUT', 'DOCKING_FAILED'])
def test_return_home_exhaustion_persists_for_background_retry(code):
    scope, _ = home_harness([{'status': 'FAILED', 'reason_code': code}] * 3)
    assert not scope['go_home_for_charging']('map.json', task_id='task')
    mission = scope['dispatch_mission']()
    assert mission['phase'] == 'WAITING_HOME'
    assert 'home_wait_signature' in mission
    assert mission['home_attempts'] == 3
    assert not scope['TASK_DISPATCH_LOCK'].locked()


def test_return_home_budget_survives_background_resume():
    scope, calls = home_harness([{'status': 'FAILED', 'reason_code': 'DOCKING_TIMEOUT'}] * 3)
    assert not scope['go_home_for_charging']('map.json', task_id='task')
    scope['query_robot_nav_state'] = lambda: {'task_result': {
        'task_id': 'task', 'status': 'FAILED', 'reason_code': 'DOCKING_TIMEOUT'}}
    scope['TASK_DISPATCH_LOCK'].acquire()
    scope['resume_interrupted_dispatch']()
    assert len([1 for url, _ in calls if url == 'home']) == 3
    assert scope['dispatch_mission']()['phase'] == 'WAITING_HOME'


def test_return_home_total_deadline_stops_background_retry():
    scope, calls = home_harness([])
    scope['dispatch_mission']({
        'map': 'map.json', 'home': {'x': 0, 'y': 0, 'theta': 0}, 'task_id': 'task',
        'remaining': [], 'phase': 'WAITING_HOME', 'home_started_at': -1000,
        'home_attempts': 0})
    assert not scope['go_home_for_charging']('map.json', task_id='task')
    assert not any(url == 'home' for url, _ in calls)
    assert scope['dispatch_mission']()['phase'] == 'WAITING_HOME'


def test_return_home_rearms_only_after_stable_environment_change():
    scope, calls = home_harness(
        [{'status': 'FAILED', 'reason_code': 'RETURN_HOME_NAVIGATION_FAILED'}] * 3 +
        [{'status': 'SUCCEEDED'}])
    now = {'value': 100.0}
    scope['time'] = SimpleNamespace(time=lambda: now['value'], monotonic=lambda: now['value'])
    state = {'state': 'IDLE', 'task_result': {'task_id': 'task', 'status': 'FAILED',
             'reason_code': 'RETURN_HOME_NAVIGATION_FAILED'},
             'navigation': {'continuation': {'ready': True}, 'health': {
                 'obstacle_signature': [8] * 12, 'scan_age_sec': 0.1,
                 'scan_message_age_sec': 0.1, 'nav2_data': {'ready': True}}}}
    scope['query_robot_nav_state'] = lambda: state
    assert not scope['go_home_for_charging']('map.json', task_id='task')

    def resume():
        scope['TASK_DISPATCH_LOCK'].acquire()
        scope['resume_interrupted_dispatch']()
        assert not scope['TASK_DISPATCH_LOCK'].locked()

    resume()
    assert len([1 for url, _ in calls if url == 'home']) == 3
    state['navigation']['health']['obstacle_signature'] = [4] + [8] * 11
    resume()
    assert len([1 for url, _ in calls if url == 'home']) == 3
    now['value'] += 4.0
    resume()
    assert len([1 for url, _ in calls if url == 'home']) == 4
    assert scope['dispatch_mission']() is None


def test_return_home_environment_rejects_stale_or_missing_observations():
    scope, _ = service_functions('return_home_environment')
    health = {'obstacle_signature': [8] * 12, 'scan_age_sec': 0.1,
              'scan_message_age_sec': 2.0, 'nav2_data': {'ready': True}}
    assert scope['return_home_environment']({'navigation': {'health': health}}) is None
    assert scope['return_home_environment']({}) is None


def test_low_battery_return_request_does_not_take_over_active_mission():
    scope, calls = home_harness([])
    scope['TASK_DISPATCH_LOCK'].acquire()
    assert not scope['go_home_for_charging']('map.json')
    assert scope['return_home_requested'].is_set()
    assert scope['TASK_DISPATCH_LOCK'].locked()
    assert not calls


@pytest.mark.parametrize('ready', [True, False])
def test_return_home_respects_cancel_or_unhealthy_gate(ready):
    scope, calls = home_harness([], ready=ready)
    if ready:
        scope['current_task_event'].set()
        scope['TASK_DISPATCH_LOCK'].acquire()
        assert not scope['go_home_for_charging']('map.json', cancel_event=scope['current_task_event'])
        assert scope['TASK_DISPATCH_LOCK'].locked()
    else:
        assert not scope['go_home_for_charging']('map.json')
        assert not scope['TASK_DISPATCH_LOCK'].locked()
    assert not any(url == 'home' for url, _ in calls)


@pytest.mark.parametrize('task_id', ['task', 123])
def test_restart_returns_home_without_replaying_point_actions(task_id):
    scope, calls = home_harness([{'status': 'SUCCEEDED'}])
    scope['dispatch_mission']({'map': 'map.json', 'home': {'x': 0, 'y': 0}, 'task_id': task_id,
                               'remaining': ['tag_12', 'tag_13'], 'phase': 'INSPECTION'})
    scope['query_robot_nav_state'] = lambda: {'state': 'IDLE', 'task_result': {
        'task_id': str(task_id), 'status': 'INTERRUPTED', 'reason_code': 'PROCESS_RESTARTED'}}
    scope['TASK_DISPATCH_LOCK'].acquire()
    scope['resume_interrupted_dispatch']()
    assert len([1 for url, _ in calls if url == 'home']) == 1
    assert not scope['TASK_DISPATCH_LOCK'].locked()
    assert scope['dispatch_mission']() is None


@pytest.mark.parametrize('status,reason', [('CANCELED', 'TASK_CANCELED'), ('INTERRUPTED', 'EMERGENCY_STOP')])
def test_restart_never_overrides_cancel_or_emergency(status, reason):
    scope, calls = home_harness([])
    scope['dispatch_mission']({'map': 'map.json', 'home': {'x': 0, 'y': 0}, 'task_id': 'task',
                               'remaining': ['tag_12'], 'phase': 'INSPECTION'})
    scope['query_robot_nav_state'] = lambda: {'task_result': {
        'task_id': 'task', 'status': status, 'reason_code': reason}}
    scope['TASK_DISPATCH_LOCK'].acquire()
    scope['resume_interrupted_dispatch']()
    assert not any(url == 'home' for url, _ in calls)
    assert not scope['TASK_DISPATCH_LOCK'].locked()


@pytest.mark.parametrize('code', ['FINALIZE_NAVIGATION_FAILED', 'DOCKING_TIMEOUT',
                                 'EMERGENCY_STOP', 'UNRECOGNIZED_FAULT', 'DOCKING_START_FAILED'])
def test_restart_rechecks_old_protected_classification_without_replaying_points(code):
    recoverable = code in {'FINALIZE_NAVIGATION_FAILED', 'DOCKING_TIMEOUT'}
    scope, calls = home_harness([{'status': 'SUCCEEDED'}] if recoverable else [])
    scope['dispatch_mission']({'map': 'map.json', 'home': {'x': 0, 'y': 0}, 'task_id': 'task',
                               'remaining': ['tag_5', 'tag_6'], 'phase': 'PROTECTED'})
    scope['query_robot_nav_state'] = lambda: {'task_result': {
        'task_id': 'task', 'status': 'FAILED', 'reason_code': code}}
    scope['TASK_DISPATCH_LOCK'].acquire()
    scope['resume_interrupted_dispatch']()
    assert len([1 for url, _ in calls if url == 'home']) == int(recoverable)
    if recoverable:
        assert scope['dispatch_mission']() is None
    else:
        assert scope['dispatch_mission']()['phase'] == 'PROTECTED'
    assert not scope['TASK_DISPATCH_LOCK'].locked()


def test_restart_does_not_return_home_after_unknown_terminal_failure():
    scope, calls = home_harness([])
    scope['dispatch_mission']({'map': 'map.json', 'home': {'x': 0, 'y': 0}, 'task_id': 'task',
                               'remaining': ['tag_5'], 'phase': 'INSPECTION'})
    scope['query_robot_nav_state'] = lambda: {'task_result': {
        'task_id': 'task', 'status': 'FAILED', 'reason_code': 'UNRECOGNIZED_FAULT'}}
    scope['TASK_DISPATCH_LOCK'].acquire()
    scope['resume_interrupted_dispatch']()
    assert not any(url == 'home' for url, _ in calls)
    assert scope['dispatch_mission']()['phase'] == 'PROTECTED'
    assert not scope['TASK_DISPATCH_LOCK'].locked()


def test_restart_old_protected_checkpoint_never_takes_over_another_task():
    scope, calls = home_harness([])
    mission = {'map': 'map.json', 'home': {'x': 0, 'y': 0}, 'task_id': 'old',
               'remaining': ['tag_5'], 'phase': 'PROTECTED'}
    scope['dispatch_mission'](mission)
    scope['query_robot_nav_state'] = lambda: {'task_result': {
        'task_id': 'new', 'status': 'FAILED', 'reason_code': 'DOCKING_TIMEOUT'}}
    scope['TASK_DISPATCH_LOCK'].acquire()
    scope['resume_interrupted_dispatch']()
    assert not any(url == 'home' for url, _ in calls)
    assert scope['dispatch_mission']() == mission


def test_already_charging_does_not_undock_to_return_home_again():
    scope, calls = home_harness([])
    scope['query_robot_nav_state'] = lambda: {'state': 'CHARGING', 'charge_signal_active': True}
    assert scope['go_home_for_charging']('map.json', task_id='task')
    assert not any(url == 'home' for url, _ in calls)
    assert scope['dispatch_mission']() is None



def test_cancel_stops_dispatch_and_clears_checkpoint_before_network_request():
    scope, calls = service_functions('dispatch_mission')
    scope['dispatch_mission']({'map': 'map.json', 'phase': 'WAITING_HOME'})
    scope['current_task_event'] = threading.Event()
    scope['return_home_requested'] = threading.Event()
    scope['return_home_requested'].set()
    scope['ROBOT_CANCEL_NAV_URL'] = 'cancel'
    scope['jsonify'] = lambda payload: payload

    def post(url, **kwargs):
        assert scope['current_task_event'].is_set()
        assert not scope['return_home_requested'].is_set()
        assert scope['dispatch_mission']() is None
        return SimpleNamespace(status_code=200, json=lambda: {'status': 'success'})

    scope['requests'].post = post
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    method = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == 'cancel_navigation')
    method.decorator_list = []
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(SOURCE), 'exec'), scope)
    assert scope['cancel_navigation']()['code'] == 0











def test_data_wait_does_not_resubmit_until_gate_passes(tmp_path):
    scope, events, _, _, points = dispatch_harness(tmp_path, results=[
        {'status': 'FAILED', 'reason_code': 'NAV2_DATA_UNAVAILABLE'}, {'status': 'SUCCEEDED'}])
    checks = []

    def ready(_):
        checks.append(True)
        assert len([p for name, p in events if name == 'navigate']) == 1
        return len(checks) >= 2

    scope['wait_navigation_ready'] = ready
    scope['current_task_event'].wait = lambda _: False
    scope['dispatch_robot_tasks'](points[:1], 'task')
    assert len(checks) == 2
    assert [p['task_point_index'] for name, p in events if name == 'navigate'] == [1, 1]
    assert [p for name, p in events if name == 'photo'] == [21007]


def test_system_failure_skips_point_after_three_attempts_and_continues(tmp_path):
    scope, events, _, _, points = dispatch_harness(tmp_path, results=[
        {'status': 'FAILED', 'reason_code': 'RECOVERY_EXHAUSTED'}] * 3)

    scope['dispatch_robot_tasks'](points, 'task')

    requests = [p for name, p in events if name == 'navigate']
    assert [p['task_point_name'] for p in requests] == [
        'tag_11', 'tag_11', 'tag_11', 'tag_12']
    assert len({p['attempt_id'] for p in requests[:3]}) == 3
    assert [p for name, p in events if name == 'photo'] == [21008]
    home = [p for name, p in events if name == 'home']
    assert home[0]['skipped_points'] == ['tag_11']


def test_emergency_during_data_wait_never_retries_or_returns_home(tmp_path):
    scope, events, _, _, points = dispatch_harness(tmp_path, results=[
        {'status': 'FAILED', 'reason_code': 'NAV2_DATA_UNAVAILABLE'}])
    scope['query_robot_nav_state'] = lambda: {'task_result': {
        'task_id': 'task', 'status': 'INTERRUPTED', 'reason_code': 'EMERGENCY_STOP'}}
    scope['dispatch_robot_tasks'](points, 'task')
    assert len([p for name, p in events if name == 'navigate']) == 1
    assert not any(name == 'home' for name, _ in events)


def test_internal_timeout_cancel_does_not_disable_background_return_home():
    scope, calls = home_harness([{'status': 'SUCCEEDED'}])
    scope['dispatch_mission']({'map': 'map.json', 'home': {'x': 0, 'y': 0}, 'task_id': 'task',
                               'remaining': ['tag_12'], 'phase': 'WAITING_HOME',
                               'canceled_attempt': 'timed-out-point'})
    scope['query_robot_nav_state'] = lambda: {'state': 'IDLE', 'task_result': {
        'task_id': 'task', 'attempt_id': 'timed-out-point', 'status': 'CANCELED', 'reason_code': 'TASK_CANCELED'}}
    scope['TASK_DISPATCH_LOCK'].acquire()
    scope['resume_interrupted_dispatch']()
    assert len([1 for url, _ in calls if url == 'home']) == 1
    assert not scope['TASK_DISPATCH_LOCK'].locked()


def test_startup_network_delay_preserves_background_return_then_recovers():
    scope, calls = home_harness([{'status': 'SUCCEEDED'}], ready=False)
    scope['dispatch_mission']({'map': 'map.json', 'home': {'x': 0, 'y': 0}, 'task_id': 'task',
                               'remaining': ['tag_12'], 'phase': 'INSPECTION'})
    scope['query_robot_nav_state'] = lambda: None
    scope['TASK_DISPATCH_LOCK'].acquire()
    scope['resume_interrupted_dispatch']()
    assert scope['dispatch_mission']()['phase'] == 'WAITING_HOME'
    assert not scope['TASK_DISPATCH_LOCK'].locked()
    assert not any(url == 'home' for url, _ in calls)
    scope['query_robot_nav_state'] = lambda: {'state': 'IDLE'}
    scope['wait_navigation_ready'] = lambda _, **__: True
    scope['TASK_DISPATCH_LOCK'].acquire()
    scope['resume_interrupted_dispatch']()
    assert len([1 for url, _ in calls if url == 'home']) == 1
    assert scope['dispatch_mission']() is None




@pytest.mark.parametrize('hour,minute,expected', [
    (0, 0, 60), (7, 59, 60), (8, 0, 85),
    (16, 59, 85), (17, 0, 60), (23, 59, 60),
])
@pytest.mark.parametrize('current', [20, 60, 85, 100])
def test_pcm_volume_policy_sets_exact_target_for_time(hour, minute, expected, current):
    from datetime import datetime, time as dt_time

    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    nodes = [node for node in tree.body if (
        isinstance(node, ast.FunctionDef) and node.name in {
            'should_use_night_volume', 'apply_volume_policy'}) or (
        isinstance(node, ast.Assign) and any(
            isinstance(target, ast.Name) and target.id in {'DEFAULT_VOLUME', 'NIGHT_VOLUME'}
            for target in node.targets))]
    writes = []
    scope = {'datetime': SimpleNamespace(now=lambda: datetime(2026, 10, 23, hour, minute)),
             'dt_time': dt_time, '_volume_lock': threading.Lock(),
             'get_current_volume': lambda: current, 'set_pcm_volume': writes.append}
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(SOURCE), 'exec'), scope)
    scope['apply_volume_policy']()
    assert writes == ([] if current == expected else [expected])
    writes.clear()
    scope['apply_volume_policy'](force=True)
    assert writes == [expected]


def test_cancel_after_original_route_does_not_start_revisits_or_home(tmp_path):
    scope, events, _, _, points = dispatch_harness(tmp_path, results=[
        {'status': 'FAILED', 'reason_code': 'GOAL_UNREACHABLE'}, {'status': 'SUCCEEDED'}])
    scope['take_and_upload_photo'] = lambda *args: scope['current_task_event'].set()
    scope['dispatch_robot_tasks'](points, 'task')
    assert [p['task_point_index'] for name, p in events if name == 'navigate'] == [1, 2]
    assert not any(name == 'home' for name, _ in events)


@pytest.mark.parametrize('revisit_succeeds', [True, False])
def test_revisit_order_is_reverse_original_indices_and_runs_actions_once(tmp_path, revisit_succeeds):
    failed = {'status': 'FAILED', 'reason_code': 'PERSISTENT_OBSTACLE'}
    success = {'status': 'SUCCEEDED'}
    scope, events, _, lock, _ = dispatch_harness(tmp_path, results=[
        success, failed, failed, success,
        success if revisit_succeeds else failed, success if revisit_succeeds else failed])
    points = [{'pointName': f'tag{i}', 'x': i, 'y': 0, 'theta': 0,
               'exeAction': [{'action': 1, 'actionId': i}]} for i in range(1, 5)]
    scope['dispatch_robot_tasks'](points, 'task')
    requests = [p for name, p in events if name == 'navigate']
    assert [p['task_point_index'] for p in requests] == [1, 2, 3, 4, 3, 2]
    assert len({p['attempt_id'] for p in requests}) == 6
    assert [p for name, p in events if name == 'photo'] == ([1, 4, 3, 2] if revisit_succeeds else [1, 4])
    assert [p['skipped_points'] for name, p in events if name == 'home'] == (
        [[]] if revisit_succeeds else [['tag2', 'tag3']])
    assert not lock.locked()


def test_three_blocked_points_are_revisited_in_reverse_before_home(tmp_path):
    scope, events, _, _, points = dispatch_harness(tmp_path, results=[
        {'status': 'FAILED', 'reason_code': 'PERSISTENT_OBSTACLE'}] * 3)
    points.extend([{'pointName': 'tag_13', 'x': 3, 'y': 0, 'exeAction': []},
                   {'pointName': 'tag_14', 'x': 4, 'y': 0, 'exeAction': []}])
    scope['dispatch_robot_tasks'](points, 'task')
    assert [p['task_point_name'] for name, p in events if name == 'navigate'] == [
        'tag_11', 'tag_12', 'tag_13', 'tag_14', 'tag_13', 'tag_12', 'tag_11']
    assert [p['skipped_points'] for name, p in events if name == 'home'] == [[]]


def test_low_battery_after_original_route_does_not_start_revisits(tmp_path):
    scope, events, _, _, points = dispatch_harness(tmp_path, results=[
        {'status': 'FAILED', 'reason_code': 'GOAL_UNREACHABLE'}, {'status': 'SUCCEEDED'}])
    original_photo = scope['take_and_upload_photo']

    def photo(*args):
        original_photo(*args)
        scope['return_home_requested'].set()

    scope['take_and_upload_photo'] = photo
    scope['dispatch_robot_tasks'](points, 'task')
    assert [p['task_point_index'] for name, p in events if name == 'navigate'] == [1, 2]
    assert [p['skipped_points'] for name, p in events if name == 'home'] == [['tag_11']]


@pytest.mark.parametrize('revisit_results,remaining,photos', [
    ([False, False], ['tag3', 'tag4'], [1, 2]),
    ([False, True], ['tag4'], [1, 2, 3]),
    ([True, False], ['tag3'], [1, 2, 4]),
])
def test_unreachable_tail_revisits_use_precheck_and_then_return_home(
        tmp_path, revisit_results, remaining, photos):
    success = {'status': 'SUCCEEDED'}
    no_path = {'status': 'FAILED', 'reason_code': 'GOAL_UNREACHABLE'}
    scope, events, _, lock, _ = dispatch_harness(tmp_path, results=[
        success, success, no_path, no_path,
        *[success if available else no_path for available in revisit_results]])
    points = [{'pointName': f'tag{i}', 'x': i, 'y': 0, 'theta': 0,
               'exeAction': [{'action': 1, 'actionId': i}]} for i in range(1, 5)]
    scope['dispatch_robot_tasks'](points, 'task')
    requests = [payload for name, payload in events if name == 'navigate']
    assert [p['task_point_name'] for p in requests] == ['tag1', 'tag2', 'tag3', 'tag4', 'tag4', 'tag3']
    assert [p['pose'].get('revisit', False) for p in requests] == [False] * 4 + [True, True]
    assert [payload for name, payload in events if name == 'photo'] == photos
    assert [p['skipped_points'] for name, p in events if name == 'home'] == [remaining]
    assert not lock.locked()
