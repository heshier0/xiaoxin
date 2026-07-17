import ast
import math
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[4]
HTTP_SERVER = (
    REPO_ROOT / 'src/navigation/robot_server/robot_server/http_server.py'
)
TASK_MANAGER = (
    REPO_ROOT /
    'src/navigation/robot_server/robot_server/navigation_task_manager.py'
)
LOCALIZATION_CONFIG = (
    REPO_ROOT / 'src/navigation/slam_control/config/m10p_2d_localization.lua'
)
POSE_GRAPH_2D = (
    REPO_ROOT / 'src/navigation/localization/cartographer/cartographer/'
    'mapping/internal/2d/pose_graph_2d.cc'
)
CONSTRAINT_BUILDER_2D = (
    REPO_ROOT / 'src/navigation/localization/cartographer/cartographer/'
    'mapping/internal/constraints/constraint_builder_2d.cc'
)


def _load_status_gate():
    tree = ast.parse(HTTP_SERVER.read_text(encoding='utf-8'))
    function = next(
        node for node in tree.body
        if isinstance(node, ast.FunctionDef)
        and node.name == '_scan_validated_relocalization_status_ok'
    )
    namespace = {'math': math}
    exec(compile(ast.Module(body=[function], type_ignores=[]),
                 str(HTTP_SERVER), 'exec'), namespace)
    return namespace['_scan_validated_relocalization_status_ok']


def _status(**overrides):
    status = {
        'accepted': True,
        'score': 0.68,
        'origin_score': 0.60,
        'correction_distance': 0.20,
        'correction_yaw': 0.10,
    }
    status.update(overrides)
    return status


def test_scan_gate_accepts_only_bounded_cartographer_match():
    gate = _load_status_gate()
    limits = (0.62, 0.65, 0.50, 0.30, 0.03, 0.08, 0.05)

    assert gate(_status(), *limits)
    assert not gate(_status(accepted=False), *limits)
    assert not gate(_status(score=0.61), *limits)
    assert not gate(_status(score=0.64, origin_score=0.50), *limits)
    assert not gate(_status(correction_distance=0.51), *limits)
    assert not gate(_status(correction_yaw=0.31), *limits)
    assert not gate(_status(score=0.67, origin_score=0.65), *limits)
    assert gate(_status(
        score=0.63, origin_score=0.65,
        correction_distance=0.08, correction_yaw=0.05), *limits)
    assert not gate(_status(score=float('nan')), *limits)
    assert not gate({}, *limits)


def test_post_goal_anchor_is_safe_by_default_and_transactional():
    text = HTTP_SERVER.read_text(encoding='utf-8')
    apply_body = text.split(
        'def _apply_scan_validated_post_goal_pose', 1)[1].split(
            'def _post_goal_self_localize_after_single_goal', 1)[0]

    assert 'ROBOT_POST_GOAL_SELF_LOCALIZATION_ENABLED", "false"' in text
    assert '/cartographer/relocalization_status' in text
    assert "phase == 'started'" in text
    assert "status.get('trajectory_id') == trajectory_id" in text
    assert apply_body.index(
        '_scan_relocalization_status_ok(status)') < apply_body.index(
            '_save_pose_to_file')
    assert '_rollback_post_goal_relocalization' in apply_body
    assert '_scan_relocalization_status_ok(status)' in text.split(
        'def _rollback_post_goal_relocalization', 1)[1].split(
            'def _apply_scan_validated_post_goal_pose', 1)[0]
    assert 'self._set_manual_relocalization_required(True, reason)' in text
    assert text.count('scan-validated anchor applied")') >= 2
    assert 'scan-validated rollback complete")' in text
    assert 'if self._manual_relocalization_required:' in text

    manager_text = TASK_MANAGER.read_text(encoding='utf-8')
    assert 'if localized is False:' in manager_text
    assert 'nav_result = self.TaskResult.FAILED' in manager_text
    assert 'navigation failed; keep auto-localization mode' not in manager_text


def test_map_editor_polls_latest_scan_instead_of_streaming_backlog():
    server_text = HTTP_SERVER.read_text(encoding='utf-8')
    editor = (
        REPO_ROOT / 'src/navigation/map_edit/map_edit/map_editor.py'
    ).read_text(encoding='utf-8')

    assert "'/current_scan'" in server_text
    assert 'def _handle_get_current_scan' in server_text
    assert 'def _poll_laser_scan' in editor
    assert "'/scan', 'sensor_msgs/LaserScan'" not in editor


def test_cartographer_and_server_share_the_same_anchor_safety_limits():
    text = POSE_GRAPH_2D.read_text(encoding='utf-8')

    assert 'kMinInitialRelocalizationScoreFloor = 0.62' in text
    assert 'kMinNontrivialInitialRelocalizationScore = 0.65' in text
    assert 'kMaxAcceptedCorrectionDistance = 0.50' in text
    assert 'kMaxAcceptedCorrectionYaw = 0.30' in text
    assert 'kMinScoreImprovement = 0.03' in text
    assert 'report_result(matched, accepted' in text


def test_stale_relocalization_workers_cannot_commit_trusted_pose():
    text = HTTP_SERVER.read_text(encoding='utf-8')
    guard = (
        'generation is not None and '
        'generation != self._current_localization_generation()'
    )
    switch_body = text.split(
        'def _switch_to_navigation_localization_if_needed_locked', 1)[1].split(
            'def _apply_manual_initial_pose', 1)[0]
    manual_body = text.split(
        'def _apply_manual_initial_pose_locked', 1)[1].split(
            'def _cache_reported_pose', 1)[0]

    assert switch_body.index(guard) < switch_body.index(
        'status = self._get_localization_status()')
    assert switch_body.rindex(guard) < switch_body.rindex(
        '_mark_pose_trusted')
    assert manual_body.rindex(guard) < manual_body.rindex(
        '_mark_pose_trusted')
    assert manual_body.rindex(guard) < manual_body.rindex(
        '_set_manual_relocalization_required(False')


def test_continuous_constraints_accept_accurate_predictions_and_gate_moves():
    text = CONSTRAINT_BUILDER_2D.read_text(encoding='utf-8')

    assert 'kMinGlobalConstraintScoreImprovement = 0.10f' in text
    assert 'kMinConstraintScoreImprovement = 0.03f' in text
    assert 'kNegligibleConstraintCorrectionDistance = 0.08' in text
    assert 'kNegligibleConstraintCorrectionYaw = 0.05' in text
    assert '!correction_is_negligible' in text
    assert 'initial_score + kMinConstraintScoreImprovement' in text


def test_continuous_localization_keeps_recovery_local():
    text = LOCALIZATION_CONFIG.read_text(encoding='utf-8')

    assert 'max_constraint_distance = 1.0' in text
    assert 'min_score = 0.65' in text
    assert 'linear_search_window = 0.8' in text
    assert 'global_sampling_ratio = 0.0' in text
