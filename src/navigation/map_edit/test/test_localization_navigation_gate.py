import ast
import math
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[4]
CLIENTS = (
    REPO_ROOT / 'src/navigation/map_edit/map_edit/map_editor.py',
    REPO_ROOT / 'tools/map_edit_pc/map_edit_pc/map_editor.py',
)
HELPERS = {
    '_localization_snapshot',
    '_format_localization_details',
    '_localization_status_text',
    '_is_localization_failure',
}


def _tree(path):
    return ast.parse(path.read_text(encoding='utf-8'))


def _editor_methods(path):
    editor = next(
        node for node in _tree(path).body
        if isinstance(node, ast.ClassDef) and node.name == 'MapEditor'
    )
    return {
        node.name: node for node in editor.body
        if isinstance(node, ast.FunctionDef)
    }


def _load_helpers(path):
    tree = _tree(path)
    nodes = []
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(
            isinstance(target, ast.Name) and
            target.id.startswith('_LOCALIZATION_ERROR_')
            for target in node.targets
        ):
            nodes.append(node)
        elif isinstance(node, ast.FunctionDef) and node.name in HELPERS:
            nodes.append(node)
    namespace = {'math': math}
    exec(compile(ast.Module(nodes, type_ignores=[]), str(path), 'exec'),
         namespace)
    return namespace


def _calls(method, name):
    return any(
        isinstance(node, ast.Call) and
        isinstance(node.func, ast.Attribute) and
        node.func.attr == name
        for node in ast.walk(method)
    )


def test_localization_failure_details_include_match_evidence():
    helpers = _load_helpers(CLIENTS[0])
    assert helpers['_LOCALIZATION_ERROR_CODES'] == {
        'manual_relocalization_required',
        'localization_switching',
        'startup_localization_pending',
        'tf_unavailable',
        'tf_stale',
        'pose_invalid',
        'pose_out_of_bounds',
        'pose_jump',
        'relocalization_no_match',
        'relocalization_safety_gate',
        'relocalization_score_too_low',
        'relocalization_distance_exceeded',
        'relocalization_yaw_exceeded',
        'relocalization_score_improvement_too_low',
        'relocalization_validation_failed',
        'relocalization_timeout',
        'startup_pose_unstable',
        'relocalization_pending',
        'localization_not_ready',
    }
    payload = {
        'error': 'Robot localization is not ready',
        'error_code': 'relocalization_score_too_low',
        'message': '匹配分数 0.577 低于桩位验证门限 0.500',
        'reason': 'safety_gate',
        'localization': {
            'mode': 'manual_initial_pose_pending',
            'config': 'm10p_2d_localization.lua',
            'navigation_ready': False,
            'pose_trusted': False,
        },
        'relocalization': {
            'score': 0.708,
            'origin_score': 0.385,
            'correction_distance': 0.915,
            'correction_yaw': 0.148,
            'matched': True,
            'accepted': False,
        },
    }

    detail = helpers['_format_localization_details'](payload)

    assert '错误代码：relocalization_score_too_low' in detail
    assert '原因：safety_gate' in detail
    assert '匹配分数=0.708；原位置分数=0.385' in detail
    assert '修正距离：0.915 m' in detail
    assert '修正角度：0.148 rad（8.48°）' in detail
    assert '匹配结果：匹配成功=是；已接受=否' in detail

    unavailable = helpers['_format_localization_details']({
        'error_code': 'startup_localization_pending',
        'localization': {'navigation_ready': False},
        'relocalization': {
            'score': None,
            'origin_score': None,
            'correction_distance': None,
            'correction_yaw': None,
            'matched': None,
            'accepted': None,
        },
    })
    assert '匹配分数=--；原位置分数=--' in unavailable
    assert '修正距离：--' in unavailable
    assert '修正角度：--' in unavailable
    assert '匹配结果：匹配成功=未知；已接受=未知' in unavailable


def test_nav_state_snapshot_drives_readiness_and_reason():
    helpers = _load_helpers(CLIENTS[0])
    switching = helpers['_localization_snapshot']({
        'localization': {
            'mode': 'switching_to_navigation_local',
            'switching': True,
            'navigation_ready': False,
        },
    })
    ready = helpers['_localization_snapshot']({
        'localization': {'navigation_ready': True},
    })
    rejected = helpers['_localization_snapshot']({
        'localization': {
            'navigation_ready': False,
            'error_code': 'relocalization_safety_gate',
            'message': 'Correction exceeded the safety limit.',
            'reason': 'safety_gate',
            'relocalization': {'score': 0.71, 'accepted': False},
        },
    })

    assert switching['error_code'] == 'localization_switching'
    assert not switching['navigation_ready']
    assert ready['navigation_ready']
    assert ready['error_code'] is None
    assert rejected['error_code'] == 'relocalization_safety_gate'
    assert rejected['reason'] == 'safety_gate'
    assert rejected['relocalization']['score'] == 0.71


def test_both_clients_gate_navigation_and_invalidate_pending_localization():
    source_methods, pc_methods = map(_editor_methods, CLIENTS)
    synchronized = (
        '_apply_localization_state',
        '_apply_navigation_state',
        '_mark_localization_pending',
        '_ensure_localization_ready',
        '_handle_navigation_api_failure',
        '_on_poll_result',
        '_fetch_navigation_state',
        'reconnect_robot',
        'publish_selected_point',
        'publish_go_home',
        'publish_all_point',
        'send_initial_pose',
        'open_map',
        'save_map',
        'start_update_mapping',
    )
    for name in synchronized:
        assert ast.dump(source_methods[name]) == ast.dump(pc_methods[name])

    for methods in (source_methods, pc_methods):
        for name in (
            'publish_selected_point', 'publish_go_home', 'publish_all_point',
        ):
            assert _calls(methods[name], '_ensure_localization_ready')
        for name in ('send_initial_pose', 'open_map'):
            assert _calls(methods[name], '_mark_localization_pending')
        assert _calls(methods['_on_poll_result'], '_apply_navigation_state')
        assert _calls(methods['_apply_navigation_state'],
                      '_apply_localization_state')
        assert not _calls(methods['_fetch_navigation_state'],
                          '_format_nav_status')
        save_map = ast.unparse(methods['save_map'])
        assert save_map.index("call_api('/save_map'") < save_map.index(
            'self.is_mapping_active = False')
        assert _calls(methods['save_map'], '_mark_localization_pending')
        assert "res.get('error_code')" in save_map
        assert "res.get('reason')" in save_map
        assert 'self.is_mapping_active = True' in ast.unparse(
            methods['start_update_mapping'])

    source_tree, pc_tree = map(_tree, CLIENTS)
    source_helpers = {
        node.name: ast.dump(node) for node in source_tree.body
        if isinstance(node, ast.FunctionDef) and node.name in HELPERS
    }
    pc_helpers = {
        node.name: ast.dump(node) for node in pc_tree.body
        if isinstance(node, ast.FunctionDef) and node.name in HELPERS
    }
    assert source_helpers == pc_helpers
