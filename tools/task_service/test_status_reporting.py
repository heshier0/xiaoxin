import ast
from pathlib import Path
from types import SimpleNamespace

import pytest


SOURCE = Path(__file__).with_name("yanglao2025_task_20260129.py")


@pytest.mark.parametrize("cloud_result", [
    "dns_error", "timeout", "http_error", "business_error", "success"])
@pytest.mark.parametrize("interval_time", [5, "12", None, 0])
def test_dispatch_continues_actions_and_queue_regardless_of_cloud_result(tmp_path, cloud_result, interval_time):
    import json
    import threading
    import uuid

    scope, _ = reporting_functions()
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    functions = [node for node in tree.body if isinstance(node, ast.FunctionDef)
                 and node.name in {"dispatch_robot_tasks", "point_requires_goal_yaw",
                                   "should_skip_failed_point", "submit_navigation_request",
                                   "normalize_photo_interval"}]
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
        return SimpleNamespace(status_code=200, json=lambda: {"status": "success"})

    def get(url, **kwargs):
        return SimpleNamespace(status_code=200, json=lambda: {
            "state": "IDLE", "is_busy": False, "nav_task_active": False,
            "status": "success"})

    scope.update({
        "requests": SimpleNamespace(post=post, get=get, RequestException=ConnectionError),
        "json": json, "uuid": uuid,
        "time": SimpleNamespace(sleep=lambda _: None),
        # 后台抓图不参与本测试，避免启动实际线程。
        "threading": SimpleNamespace(Thread=lambda **kwargs:
                                     photo_threads.append(kwargs) or SimpleNamespace(start=lambda: None)),
        "current_task_event": threading.Event(), "upload_photo_event": threading.Event(),
        "TASK_DISPATCH_LOCK": lock,
        "ROBOT_NAV_STATE_URL": "nav_state", "ROBOT_DEPTH_STATUS_URL": "depth_status",
        "ROBOT_NAV_URL": "navigate", "ROBOT_JSON_PATH": robot_json,
        "get_robot_id": lambda: "robot-1", "periodic_upload_worker": lambda *_: None,
        "wait_robot_arrive": lambda attempt_id: {"attempt_id": attempt_id,
                                                "status": "SUCCEEDED"},
        "take_and_upload_photo": lambda action_id, _: events.append(("photo", action_id)),
        "publish_head_position": lambda *_: True,
        "GlobalConfig": SimpleNamespace(v_total_travel=100, h_total_travel=100),
        "go_home_for_charging": lambda *args, **kwargs: events.append(("home", kwargs)),
    })
    exec(compile(ast.Module(body=functions, type_ignores=[]), str(SOURCE), "exec"), scope)
    points = [{"pointName": name, "x": idx, "y": 0, "theta": 0,
               "exeAction": [{"action": 1, "actionId": action_id}]}
              for idx, (name, action_id) in enumerate(
                  [("tag_11", 21007), ("tag_12", 21008)], start=1)]

    scope["dispatch_robot_tasks"](points, "task-1", interval_time)

    assert photo_threads[0]["args"] == ("task-1", "robot-1", 12 if interval_time == "12" else 5)

    assert [name for name, _ in events] == [
        "cloud", "navigate", "cloud", "robot", "photo",
        "navigate", "cloud", "robot", "photo", "home"]
    assert [payload for name, payload in events if name == "cloud"] == [
        {"taskId": "task-1", "taskStatus": 1},
        {"taskId": "task-1", "taskStatus": 1, "taskPointIndex": 1, "pointName": "tag_11"},
        {"taskId": "task-1", "taskStatus": 1, "taskPointIndex": 2, "pointName": "tag_12"},
    ]
    assert [payload["task_point_name"] for name, payload in events
            if name == "navigate"] == ["tag_11", "tag_12"]
    assert [payload for name, payload in events if name == "photo"] == [21007, 21008]
    assert not lock.locked()


def reporting_functions():
    names = {"cloud_response_success", "update_task_state", "report_pending_task_result",
             "retry_pending_task_results"}
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    functions = [node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name in names]
    calls = []

    def post(url, **kwargs):
        calls.append((url, kwargs))
        return SimpleNamespace(status_code=200, text='{"code":200,"success":true}',
                               json=lambda: {"code": 200, "success": True})

    scope = {
        "requests": SimpleNamespace(post=post),
        "logger": SimpleNamespace(info=lambda *_: None, warning=lambda *_: None,
                                  error=lambda *_: None),
        "UPDATE_TASK_STATE_URL": "cloud",
        "ROBOT_ACK_TASK_RESULT_URL": "robot",
        "TASK_STATUS_FAILED": 4,
    }
    exec(compile(ast.Module(body=functions, type_ignores=[]), str(SOURCE), "exec"), scope)
    return scope, calls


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


def test_only_explicit_optional_failed_points_can_be_skipped():
    tree = ast.parse(SOURCE.read_text(encoding="utf-8"))
    function = next(
        node for node in tree.body
        if isinstance(node, ast.FunctionDef) and
        node.name == "should_skip_failed_point")
    scope = {}
    exec(compile(ast.Module(body=[function], type_ignores=[]),
                 str(SOURCE), "exec"), scope)
    skip = scope["should_skip_failed_point"]

    assert skip({"allowSkip": True}, {"status": "FAILED"})
    assert not skip({}, {"status": "FAILED"})
    assert not skip({"allowSkip": True}, {"status": "CANCELED"})
    for code in ('RECOVERY_EXHAUSTED', 'RECOVERY_ERROR', 'NAVIGATION_HEALTH_UNAVAILABLE',
                 'FINALIZE_LOCALIZATION_UNAVAILABLE'):
        assert not skip({'allowSkip': True}, {'status': 'FAILED', 'reason_code': code})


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
