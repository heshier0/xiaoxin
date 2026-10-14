import ast
import math
from pathlib import Path
import sys
import types


if 'geometry_msgs.msg' not in sys.modules:
    geometry_msgs = types.ModuleType('geometry_msgs')
    geometry_msgs.msg = types.ModuleType('geometry_msgs.msg')
    geometry_msgs.msg.PoseStamped = type('PoseStamped', (), {})
    geometry_msgs.msg.Twist = type('Twist', (), {})
    sys.modules['geometry_msgs'] = geometry_msgs
    sys.modules['geometry_msgs.msg'] = geometry_msgs.msg

from robot_server import navigation_task_manager


REPO_ROOT = Path(__file__).resolve().parents[4]
HTTP_SERVER = (
    REPO_ROOT / 'src/navigation/robot_server/robot_server/http_server.py'
)


def _ready(required, status, age):
    predicate = getattr(
        navigation_task_manager, 'depth_obstacle_status_ready', None)
    assert callable(predicate), 'depth_obstacle_status_ready is missing'
    return predicate(required, status, age)


def _error(required, status, age, **kwargs):
    predicate = getattr(
        navigation_task_manager, 'depth_obstacle_status_error', None)
    assert callable(predicate), 'depth_obstacle_status_error is missing'
    return predicate(required, status, age, **kwargs)


def test_default_mode_can_run_without_depth_status():
    assert _ready(False, None, float('inf')) is True


def test_required_mode_rejects_missing_unhealthy_or_stale_depth():
    assert _ready(True, None, 0.0) is False
    assert _ready(True, {'healthy': False}, 0.0) is False
    assert _ready(True, {'pipeline_ready': False}, 0.0) is False
    assert _ready(True, {'healthy': True}, 10.1) is False
    assert _ready(True, {'pipeline_ready': True}, 10.1) is False


def test_required_mode_accepts_fresh_healthy_depth_with_zero_output_points():
    status = {
        'pipeline_ready': True,
        'healthy': True,
        'output_points': 0,
        'front_corridor_points': 0,
        'closest_x': None,
    }
    assert _ready(True, status, 0.5) is True
    assert _ready(True, status, 4.5) is True
    assert _error(True, status, 0.5) is None


def test_required_mode_accepts_fresh_healthy_depth():
    status = {
        'healthy': True,
        'front_corridor_points': 0,
        'closest_x': None,
    }
    assert _ready(True, status, 0.5) is True
    assert _ready(True, status, 4.5) is True


def test_required_mode_allows_nav2_to_handle_obstacles_by_default():
    corridor = {
        'healthy': True,
        'front_corridor_points': 4,
        'closest_x': 1.0,
    }
    too_close = {
        'healthy': True,
        'front_corridor_points': 0,
        'closest_x': 0.7,
    }

    assert _error(True, corridor, 0.5) is None
    assert _error(True, too_close, 0.5) is None


def test_explicit_clear_scene_diagnostic_reports_false_obstacle():
    status = {
        'healthy': True,
        'front_corridor_points': 4,
        'closest_x': 0.7,
    }

    assert _error(
        True, status, 0.5, require_clear_on_start=True,
    ) == 'depth_false_obstacle'


def test_all_navigation_handlers_use_depth_required_gate():
    text = HTTP_SERVER.read_text(encoding='utf-8')
    for handler, next_handler in (
        ('_handle_navigate_to_pose', '_handle_follow_waypoints'),
        ('_handle_follow_waypoints', '_handle_go_home'),
        ('_handle_go_home', '_handle_check_reachability'),
    ):
        body = text.split(f'def {handler}', 1)[1].split(f'def {next_handler}', 1)[0]
        assert '_depth_required_navigation_error()' in body


def test_robot_server_defaults_to_depth_shadow_mode_without_external_startup_env():
    text = HTTP_SERVER.read_text(encoding='utf-8')

    assert 'REQUIRE_DEPTH_OBSTACLES", "false"' in text
    assert 'RECORD_RAW_DEPTH_POINTS", "false"' in text
    assert 'ROBOT_DEPTH_SANITY_REQUIRE_CLEAR_ON_START", "false"' in text


def test_raw_depth_debug_topics_are_configurable():
    tree = ast.parse(HTTP_SERVER.read_text(encoding='utf-8'))
    assignments = {
        target.id: ast.literal_eval(node.value)
        for node in tree.body
        if isinstance(node, ast.Assign)
        for target in node.targets
        if isinstance(target, ast.Name)
        and target.id == 'RAW_DEPTH_DEBUG_BAG_TOPICS'
    }

    assert assignments['RAW_DEPTH_DEBUG_BAG_TOPICS'] == [
        '/camera_lower/camera_lower/depth/color/points',
        '/camera_lower/camera_lower/depth/points',
        '/camera_lower/camera_lower/points',
    ]
    assert '/depth_obstacle_filter/status' in HTTP_SERVER.read_text(
        encoding='utf-8').split('RAW_DEPTH_DEBUG_BAG_TOPICS', 1)[0]


def test_http_gate_returns_distinct_false_obstacle_error():
    text = HTTP_SERVER.read_text(encoding='utf-8')

    assert "'error': 'depth_false_obstacle'" in text
    assert "'depth_status':" in text
    assert "/depth_obstacle_status" in text


def test_current_pose_includes_canonical_depth_summary():
    tree = ast.parse(HTTP_SERVER.read_text(encoding='utf-8'))
    server_class = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == 'NavigationServer')
    method = next(
        node for node in server_class.body
        if isinstance(node, ast.FunctionDef)
        and node.name == '_handle_get_current_pose')
    namespace = {
        'jsonify': lambda payload: payload,
        'math': math,
        'rclpy': types.SimpleNamespace(
            time=types.SimpleNamespace(Time=lambda: None)),
    }
    exec(compile(
        ast.Module(body=[method], type_ignores=[]),
        str(HTTP_SERVER),
        'exec',
    ), namespace)

    navigator = types.SimpleNamespace(
        tf_buffer=types.SimpleNamespace(
            can_transform=lambda *args: True),
        getCurrentPose=lambda: (-2.9, 1.9, 3.14),
    )
    server = types.SimpleNamespace(
        navigator=navigator,
        _depth_obstacle_status_payload=lambda: {
            'ready': True,
            'state': 'ready',
            'status_age': 0.2,
        },
        _cache_reported_pose=lambda *args: None,
        _try_recover_startup_localization_ready=lambda *args: None,
        _get_localization_status=lambda: {
            'pose_trusted': True, 'navigation_ready': True},
    )

    payload, status = namespace['_handle_get_current_pose'](server)

    assert status == 200
    assert payload['depth'] == {
        'ready': True,
        'state': 'ready',
        'reason': '',
        'status_age': 0.2,
    }

    server._get_localization_status = lambda: {
        'pose_trusted': False, 'navigation_ready': False}
    invalid, invalid_status = namespace['_handle_get_current_pose'](server)
    assert invalid_status == 200
    assert invalid['localized'] is False
    assert invalid['pose'] is None
