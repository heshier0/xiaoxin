import ast
from pathlib import Path
from types import SimpleNamespace


SOURCE = Path(__file__).with_name("yanglao2025_task_20260129.py")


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
                                  "timeout": 30})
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
