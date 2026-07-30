import ast
import contextlib
import math
import time
from pathlib import Path
from types import SimpleNamespace


def test_current_scan_replaces_non_finite_ranges_for_browser_json():
    source = Path(__file__).parents[1] / 'robot_server' / 'http_server.py'
    tree = ast.parse(source.read_text(encoding='utf-8'))
    method = next(
        node for node in ast.walk(tree)
        if isinstance(node, ast.FunctionDef) and node.name == '_handle_get_current_scan')
    isolated = ast.Module(body=[method], type_ignores=[])
    namespace = {'math': math, 'time': time, 'jsonify': lambda data: data}
    exec(compile(ast.fix_missing_locations(isolated), str(source), 'exec'), namespace)

    scan = SimpleNamespace(
        angle_min=0.0, angle_increment=0.1, range_min=0.01,
        range_max=30.0, ranges=[1.0, math.nan, math.inf])
    server = SimpleNamespace(
        _scan_lock=contextlib.nullcontext(), _last_scan=scan, _last_scan_time=0.0)
    payload, status = namespace['_handle_get_current_scan'](server)

    assert status == 200
    assert payload['ranges'] == [1.0, None, None]
