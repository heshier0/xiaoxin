import ast
from pathlib import Path


def test_periodic_http_polls_do_not_block_qt_thread():
    source = Path(__file__).parents[1] / 'map_edit' / 'map_editor.py'
    tree = ast.parse(source.read_text(encoding='utf-8'))
    editor = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == 'MapEditor'
    )
    methods = {
        node.name: node for node in editor.body if isinstance(node, ast.FunctionDef)
    }

    for name in ('_poll_robot_pose', '_poll_laser_scan', 'poll_navigation_state'):
        calls = [node for node in ast.walk(methods[name]) if isinstance(node, ast.Call)]
        assert any(
            isinstance(call.func, ast.Attribute)
            and call.func.attr == '_submit_poll'
            for call in calls
        )
        assert not any(
            isinstance(call.func, ast.Attribute)
            and isinstance(call.func.value, ast.Name)
            and call.func.value.id == 'requests'
            for call in calls
        )
