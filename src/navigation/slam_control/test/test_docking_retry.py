from slam_control.docking_retry import retry_lane_target, retry_shift_delta


def test_retry_lane_pattern_is_symmetric_and_bounded():
    targets = [retry_lane_target(i, 0.04, 0.08) for i in range(1, 5)]
    assert targets == [0.04, -0.04, 0.08, -0.08]


def test_retry_shift_delta_moves_between_absolute_lanes():
    delta, target = retry_shift_delta(0.0, 1, 0.04, 0.08)
    assert round(delta, 6) == 0.04
    assert round(target, 6) == 0.04

    delta, target = retry_shift_delta(0.04, 2, 0.04, 0.08)
    assert round(delta, 6) == -0.08
    assert round(target, 6) == -0.04

    delta, target = retry_shift_delta(-0.04, 3, 0.04, 0.08)
    assert round(delta, 6) == 0.12
    assert round(target, 6) == 0.08
