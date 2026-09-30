import ast
import logging
from pathlib import Path
from types import SimpleNamespace, MethodType

from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from rclpy.parameter import Parameter


def make_server():
    source = Path(__file__).resolve().parents[1] / 'robot_server/http_server_v2.py'
    cls = next(n for n in ast.parse(source.read_text()).body
               if isinstance(n, ast.ClassDef) and n.name == 'NavigationServerV2')
    names = {'_begin_docking_localization', '_end_docking_localization',
             '_request_amcl_nomotion_update'}
    ns = dict(GetParameters=GetParameters, SetParametersAtomically=SetParametersAtomically,
              Parameter=Parameter, logger=logging.getLogger(__name__))
    methods = [n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
    exec(compile(ast.Module(body=methods, type_ignores=[]), str(source), 'exec'), ns)
    calls = []
    server = SimpleNamespace(
        _dock_amcl_hold=False, _dock_amcl_saved_parameters=None,
        _amcl_get_parameters='get', _amcl_set_parameters='set',
        _amcl_runtime_health=lambda **kw: (True, ''),
        _mark_pose_untrusted=lambda reason: calls.append(reason))
    for name in names:
        setattr(server, name, MethodType(ns[name], server))
    server._request_amcl_nomotion_update = lambda: calls.append('refresh')

    def call(client, request):
        if client == 'get':
            return SimpleNamespace(values=[
                Parameter('update_min_d', value=0.07).to_parameter_msg().value,
                Parameter('update_min_a', value=0.04).to_parameter_msg().value])
        calls.append([p.value.double_value for p in request.parameters])
        return SimpleNamespace(result=SimpleNamespace(successful=True, reason=''))
    server._amcl_parameter_call = call
    return server, calls, ns


def test_hold_restores_original_thresholds_and_is_idempotent():
    s, calls, ns = make_server()
    assert s._begin_docking_localization()
    assert calls == [[1e6, 1e6]]
    # 即使没有 ROS 客户端，冻结期间也不能发送无运动强制更新。
    assert ns['_request_amcl_nomotion_update'](s) is False
    assert s._end_docking_localization()
    assert calls[1] == [0.07, 0.04]
    assert not s._dock_amcl_hold
    before = list(calls)
    assert s._end_docking_localization()
    assert calls == before


def test_rejected_hold_restores_saved_parameters():
    s, calls, _ = make_server()
    original = s._amcl_parameter_call
    def reject_hold(client, request):
        if client == 'set' and request.parameters[0].value.double_value == 1e6:
            return SimpleNamespace(result=SimpleNamespace(successful=False, reason='rejected'))
        return original(client, request)
    s._amcl_parameter_call = reject_hold
    assert not s._begin_docking_localization()
    assert not s._dock_amcl_hold
    assert calls[0] == [0.07, 0.04]


def test_restore_failure_keeps_navigation_blocked():
    s, _, _ = make_server()
    assert s._begin_docking_localization()
    s._amcl_parameter_call = lambda *args: (_ for _ in ()).throw(RuntimeError('timeout'))
    assert not s._end_docking_localization()
    assert s._dock_amcl_hold
    assert s._dock_amcl_saved_parameters is not None
