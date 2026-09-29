import ast
import math
from pathlib import Path
import types

from slam_control.motion_consistency import motion_sign


SOURCE = Path(__file__).resolve().parents[1] / 'slam_control' / 'wheel_odom_from_foot.py'


def load_reconcile_method():
    tree = ast.parse(SOURCE.read_text(encoding='utf-8'))
    cls = next(
        node for node in tree.body
        if isinstance(node, ast.ClassDef) and node.name == 'WheelOdomFromFoot')
    method = next(
        node for node in cls.body
        if isinstance(node, ast.FunctionDef)
        and node.name == '_reconcile_feedback_sign_from_encoder')
    ns = {'math': math, 'motion_sign': motion_sign}
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(SOURCE), 'exec'), ns)
    return ns[method.name]


def make_node():
    logger = types.SimpleNamespace(warning=lambda *_args: None)
    return types.SimpleNamespace(
        _direction_cmd_min_speed=0.02,
        _direction_measured_min_speed=0.015,
        _feedback_sign_repair_enabled=True,
        _feedback_sign_repair_max_abs_cmd_wz=0.10,
        _feedback_sign_repair_candidate_count=0,
        _direction_mismatch_consecutive=3,
        _feedback_sign_repair_applied_count=0,
        get_logger=lambda: logger,
    )


def call(node, *args):
    method = types.MethodType(load_reconcile_method(), node)
    return method(*args)


def test_repairs_only_after_three_way_direction_consensus_is_persistent():
    node = make_node()
    args = (-0.04, 0.0, 0.04, 0.04, -0.04, -0.04)

    assert call(node, *args) == (0.04, 0.04, False)
    assert call(node, *args) == (0.04, 0.04, False)
    left, right, repaired = call(node, *args)

    assert repaired is True
    assert left == -0.04
    assert right == -0.04


def test_does_not_repair_when_encoder_does_not_agree_with_command():
    node = make_node()
    result = call(node, -0.04, 0.0, 0.04, 0.04, 0.04, 0.04)
    assert result == (0.04, 0.04, False)
    assert node._feedback_sign_repair_candidate_count == 0


def test_does_not_repair_during_nontrivial_turning_command():
    node = make_node()
    args = (-0.04, 0.20, 0.04, 0.04, -0.04, -0.04)
    for _ in range(5):
        assert call(node, *args) == (0.04, 0.04, False)
    assert node._feedback_sign_repair_candidate_count == 0
