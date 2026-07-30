import ast
import os
from pathlib import Path
from tempfile import TemporaryDirectory


def _map_handler(name, namespace):
    source = Path(__file__).parents[1] / 'robot_server' / 'http_server.py'
    tree = ast.parse(source.read_text(encoding='utf-8'))
    method = next(node for node in ast.walk(tree)
                  if isinstance(node, ast.FunctionDef) and node.name == name)
    exec(compile(ast.fix_missing_locations(ast.Module(body=[method], type_ignores=[])),
                 str(source), 'exec'), namespace)
    return namespace[name]


def test_map_sync_lists_only_map_bundles_and_rejects_other_files():
    with TemporaryDirectory() as directory:
        for name in ('floor.yaml', 'floor.pgm', 'floor.pbstream', 'floor.json', 'secret.txt'):
            Path(directory, name).write_text('x', encoding='utf-8')
        sent = []
        namespace = {
            'os': os,
            'MAP_BASE_DIR': f'{directory}{os.sep}',
            'MAP_SYNC_SUFFIXES': ('.yaml', '.pgm', '.pbstream', '.json'),
            'jsonify': lambda data: data,
            'send_from_directory': lambda base, name, as_attachment: sent.append((base, name, as_attachment)),
            'logger': type('Logger', (), {'warning': lambda *args: None})(),
        }
        listed = _map_handler('_handle_list_map_files', namespace)
        downloaded = _map_handler('_handle_get_map_file', namespace)

        payload, status = listed(None)
        assert status == 200
        assert payload['maps'] == [{
            'name': 'floor',
            'files': ['floor.json', 'floor.pbstream', 'floor.pgm', 'floor.yaml'],
        }]

        assert downloaded(None, 'floor.yaml') is None
        assert sent == [(f'{directory}{os.sep}', 'floor.yaml', True)]
        assert downloaded(None, '../secret.txt') == ({'error': 'map_file_not_found'}, 404)
