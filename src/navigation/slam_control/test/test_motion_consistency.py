import math

from slam_control.motion_consistency import (
    directions_disagree,
    motion_sign,
    signed_longitudinal_displacement,
)


def test_motion_sign_uses_deadband():
    assert motion_sign(0.01, 0.02) == 0
    assert motion_sign(0.03, 0.02) == 1
    assert motion_sign(-0.03, 0.02) == -1


def test_direction_disagreement_requires_significant_opposite_motion():
    assert directions_disagree(-0.04, 0.04, 0.02, 0.015) is True
    assert directions_disagree(-0.04, -0.04, 0.02, 0.015) is False
    assert directions_disagree(-0.04, 0.005, 0.02, 0.015) is False


def test_signed_longitudinal_displacement_preserves_reverse_direction():
    assert signed_longitudinal_displacement(0.0, 0.0, 0.0, -0.2, 0.0) == -0.2
    assert abs(signed_longitudinal_displacement(
        0.0, 0.0, math.pi / 2.0, 0.0, -0.2) + 0.2) < 1e-9
