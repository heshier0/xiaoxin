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
    assert 'ROBOT_POSE_PERSISTENCE_ENABLED", "true"' in text
    assert 'ROBOT_AUTO_RESTORE_LAST_POSE", "true"' in text
    assert 'STARTUP_RELOCALIZATION_PROBE_RETRY_COOLDOWN_SEC", "30.0"' in text
    assert 'SEEDED_RELOCALIZATION_MIN_ORIGIN_SCORE = max(\n    0.50,' in text
    assert 'self.post_goal_self_localization_enabled = False' in text
    assert 'self.queue_odom_map_fusion_enabled = False' in text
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
    rollback_body = text.split(
        'def _rollback_post_goal_relocalization', 1)[1].split(
            'def _apply_scan_validated_post_goal_pose', 1)[0]
    assert '_set_manual_relocalization_required(True' not in rollback_body
    assert rollback_body.count(
        '_set_manual_relocalization_required(False, reason)') == 1
    assert rollback_body.count('return _fail_current_rollback(') == 5
    assert 'return None if self._rollback_post_goal_relocalization' not in apply_body
    apply_entry = text.split(
        'def _apply_scan_validated_post_goal_pose(self,', 1)[1].split(
            'def _apply_scan_validated_post_goal_pose_locked', 1)[0]
    assert 'post-goal Cartographer trajectory re-seeding is "' in apply_entry
    assert '"disabled"' in apply_entry
    assert 'return None' in apply_entry
    assert '_relocalization_transaction_lock' not in apply_entry
    odom_fusion_entry = text.split(
        'def _maybe_correct_map_pose_from_wheel_odom(self,', 1)[1].split(
            'def _maybe_correct_map_pose_from_wheel_odom_locked', 1)[0]
    assert 'trajectory re-seeding is disabled' in odom_fusion_entry
    assert 'return True' in odom_fusion_entry
    assert 'setInitialPoseByPoint' not in odom_fusion_entry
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
    assert "result.get('status') == 'pending'" in editor
    assert '位置误差不超过1.2米' in editor
    assert '方向误差不超过45度' in editor


def test_manual_candidate_floor_does_not_relax_automatic_acceptance():
    text = POSE_GRAPH_2D.read_text(encoding='utf-8')
    server = HTTP_SERVER.read_text(encoding='utf-8')

    assert 'kMinInitialRelocalizationCandidateScore = 0.40' in text
    assert 'kMinInitialRelocalizationScoreFloor = 0.62' in text
    assert 'kMinNontrivialInitialRelocalizationScore = 0.65' in text
    assert 'kLocalLinearSearchWindow = 1.20' in text
    assert 'kMaxAcceptedCorrectionDistance = 0.50' in text
    assert 'kMaxAcceptedCorrectionYaw = 0.30' in text
    assert 'kMinScoreImprovement = 0.03' in text
    assert 'kMinInitialRelocalizationCandidateScore,\n      &score' in text
    assert 'report_result(matched, accepted' in text
    assert 'ROBOT_MANUAL_RELOCALIZATION_MIN_CANDIDATE_SCORE", "0.40"' in server
    assert 'ROBOT_MANUAL_RELOCALIZATION_MAX_CORRECTION_DISTANCE", "1.20"' in server
    assert 'ROBOT_MANUAL_RELOCALIZATION_MAX_CORRECTION_YAW", "0.7853981634"' in server
    assert (
        'self.manual_relocalization_max_correction_distance = min(\n'
        '            1.20,' in server)
    assert 'self.manual_relocalization_max_correction_yaw = min(' in server


def test_stale_relocalization_workers_cannot_commit_trusted_pose():
    text = HTTP_SERVER.read_text(encoding='utf-8')
    switch_body = text.split(
        'def _switch_to_navigation_localization_if_needed_locked', 1)[1].split(
            'def _apply_manual_initial_pose', 1)[0]
    manual_body = text.split(
        'def _apply_manual_initial_pose_locked', 1)[1].split(
            'def _cache_reported_pose', 1)[0]
    manual_apply_body = manual_body.split(
        'def _rollback_manual_initial_pose', 1)[0]
    manual_handler = text.split(
        'def _handle_set_initial_pose', 1)[1].split(
            'def _handle_get_nav_state', 1)[0]
    restore_body = text.split(
        'def _restore_initial_pose_when_ready_locked', 1)[1].split(
            'def _wait_startup_global_localization_ready', 1)[0]
    save_body = text.split(
        'def _save_pose_to_file', 1)[1].split(
            'def _restore_initial_pose_when_ready', 1)[0]
    transition_body = text.split(
        'def _begin_localization_transition', 1)[1].split(
            'def _mark_pose_untrusted', 1)[0]
    untrusted_body = text.split(
        'def _mark_pose_untrusted', 1)[1].split(
            'def _mark_pose_trusted', 1)[0]
    pose_save_loop = text.split(
        'def _pose_save_loop', 1)[1].split(
            'def _dock_startup_recovery_loop', 1)[0]

    assert switch_body.index(
        'commit_generation != self._current_localization_generation()') < switch_body.index(
        'status = self._get_localization_status()')
    assert switch_body.count(
        '_commit_navigation_localization_ready(') == 3
    assert (
        'if commit_generation == self._current_localization_generation():'
        in switch_body
    )
    assert manual_apply_body.rindex(
        'commit_generation != self._current_localization_generation()') < manual_apply_body.rindex(
        '_commit_navigation_localization_ready(')
    assert manual_apply_body.rindex(
        '_commit_navigation_localization_ready(') < manual_apply_body.rindex(
        '_set_manual_relocalization_required(')
    assert manual_apply_body.index(
        '_publish_initial_pose_and_wait_status(') < manual_apply_body.index(
            '_commit_navigation_localization_ready(')
    assert '_scan_relocalization_seed_pose_ok(' not in manual_apply_body
    assert manual_apply_body.count(
        '_publish_initial_pose_and_wait_status(') == 2
    assert '_manual_relocalization_candidate_ok(' in manual_apply_body
    assert '_manual_relocalization_within_tolerance(' in manual_apply_body
    assert '_rollback_manual_initial_pose(' in manual_apply_body
    assert '_manual_relocalization_candidate_ok(' not in switch_body
    assert manual_apply_body.index(
        '_commit_navigation_localization_ready(') < manual_apply_body.index(
            '_save_pose_to_file(')
    assert 'generation=commit_generation' in manual_apply_body
    assert '_save_pose_to_file(' not in manual_handler
    assert '"status": "pending"' not in manual_handler
    assert "'status': 'pending'" in manual_handler
    assert restore_body.index(
        '_publish_initial_pose_and_wait_status(') < restore_body.index(
            '_switch_to_navigation_localization_if_needed(')
    assert restore_body.index(
        '_scan_relocalization_seed_pose_ok(') < restore_body.index(
            '_switch_to_navigation_localization_if_needed(')
    assert restore_body.index(
        '_switch_to_navigation_localization_if_needed(') < restore_body.index(
            '_save_pose_to_file(')
    assert 'generation=generation' in restore_body
    assert '_publish_initial_pose_and_wait_status(' in switch_body
    assert '_scan_relocalization_seed_pose_ok(' in switch_body
    assert switch_body.index(
        '_scan_relocalization_seed_pose_ok(') < switch_body.rindex(
            '_commit_navigation_localization_ready(')
    assert 'self._pose_trusted.clear()' in transition_body
    assert 'self._pose_save_enabled.clear()' in transition_body
    assert 'self._pose_trusted.clear()' in untrusted_body
    assert 'self._pose_save_enabled.clear()' in untrusted_body
    assert 'generation = self._current_localization_generation()' in pose_save_loop
    assert 'generation=generation' in pose_save_loop
    assert 'generation != self._localization_generation' in save_body
    assert 'not self._navigation_localization_ready.is_set()' in save_body
    assert 'not self._pose_trusted.is_set()' in save_body
    assert 'os.replace(temporary_file, POSE_SAVE_FILE)' in save_body
    rollback_body = text.split(
        'def _rollback_post_goal_relocalization', 1)[1].split(
            'def _apply_scan_validated_post_goal_pose', 1)[0]
    assert 'generation=generation' in rollback_body
    assert 'with self._localization_generation_lock:' in rollback_body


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
