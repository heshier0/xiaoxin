import math
from types import SimpleNamespace

from slam_control.motion_safety import forward_scan_is_safe, rotation_scan_is_safe, scan_pose_sweep_is_safe


def put_point(message, x, y):
    dx, dy = x - 0.29374, -(y + 0.003)
    angle = math.atan2(dy, dx)
    index = round((angle - message.angle_min) / message.angle_increment) % len(message.ranges)
    message.ranges[index] = math.hypot(dx, dy)


def test_retrace_relaxes_only_coverage_for_short_straight_reverse():
    message = front_scan()
    poses = [(0, 0, 0), (-0.2, 0, 0)]
    assert not scan_pose_sweep_is_safe(message, poses, require_observation=False)
    assert scan_pose_sweep_is_safe(message, poses, require_observation=False, retrace_only=True)
    assert not scan_pose_sweep_is_safe(message, [(0, 0, 0), (-0.2, 0, 0.1)],
                                       require_observation=False, retrace_only=True)
    assert not scan_pose_sweep_is_safe(message, [(0, 0, 0), (-0.4, 0, 0)],
                                       require_observation=False, retrace_only=True)
    message = scan()
    put_point(message, -0.4, 0)
    assert not scan_pose_sweep_is_safe(message, poses, require_observation=False, retrace_only=True)


def test_starting_body_echo_does_not_block_forward_or_create_rear_observation():
    message = front_scan()
    put_point(message, 0.275, -0.18)
    assert forward_scan_is_safe(message, 0.3, 0.0)
    assert not rotation_scan_is_safe(message, -2 * math.pi)
    assert not scan_pose_sweep_is_safe(message, [(0, 0, 0), (-0.2, 0, 0)])


def test_existing_side_padding_allows_parallel_escape_but_not_approach():
    message = scan()
    put_point(message, 0.294, -0.325)
    assert forward_scan_is_safe(message, 0.3, 0.0)
    assert forward_scan_is_safe(message, 0.3, 0.3)
    assert not forward_scan_is_safe(message, 0.3, -0.3)
    assert not rotation_scan_is_safe(message, -0.2, require_observation=False)


def test_front_padding_echo_still_blocks_forward_motion():
    message = scan()
    put_point(message, 0.40, 0.0)
    assert not forward_scan_is_safe(message, 0.3, 0.0)


def test_new_side_obstacle_keeps_full_padding_and_blind_scan_stays_blocked():
    message = scan()
    put_point(message, 0.55, -0.325)
    assert not forward_scan_is_safe(message, 0.3, 0.0)
    message.ranges = [float('inf')] * len(message.ranges)
    for y in (-0.15, -0.20, -0.25):
        put_point(message, 0.275, y)
    assert not forward_scan_is_safe(message, 0.3, 0.0)


def scan():
    return SimpleNamespace(angle_min=-math.pi, angle_increment=2 * math.pi / 720,
                           range_min=0.01, range_max=10.0, ranges=[3.0] * 720)


def test_clear_observed_rotation_and_translation_are_allowed():
    assert rotation_scan_is_safe(scan(), -math.pi)
    assert scan_pose_sweep_is_safe(scan(), [(0.0, 0.0, 0.0), (0.5, 0.0, 0.0)])


def test_nominal_full_circle_cannot_hide_unknown_rear_sweep():
    message = scan()
    message.ranges = [float('inf') if math.cos(message.angle_min + i * message.angle_increment) < 0
                      else distance for i, distance in enumerate(message.ranges)]
    assert not rotation_scan_is_safe(message, 0.2)
    assert not rotation_scan_is_safe(message, -2 * math.pi)
    assert not scan_pose_sweep_is_safe(message, [(0.0, 0.0, 0.0), (-0.2, 0.0, 0.0)])


def test_unknown_ray_outside_requested_sweep_does_not_block_motion():
    message = scan()
    message.ranges[90] = float('inf')
    assert rotation_scan_is_safe(message, 0.2)


def test_obstacle_between_sparse_path_poses_is_not_skipped():
    message = scan()
    message.ranges[360] = 0.65
    assert not scan_pose_sweep_is_safe(message, [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)])


def test_stopfront_envelope_rejects_path_before_body_collision():
    message = scan()
    message.ranges[360] = 0.40
    assert scan_pose_sweep_is_safe(message, [(0.0, 0.0, 0.0)])
    assert not scan_pose_sweep_is_safe(message, [(0.0, 0.0, 0.0)], front=0.75)


def test_invalid_geometry_and_nonfinite_path_fail_closed():
    message = scan()
    message.angle_increment = 0
    assert not rotation_scan_is_safe(message, 0.2)
    assert not scan_pose_sweep_is_safe(scan(), [(float('nan'), 0.0, 0.0)])


def front_scan():
    message = scan()
    message.angle_min = -math.radians(100)
    message.angle_increment = math.radians(200) / 719
    return message


def test_front_view_can_validate_forward_detour_without_rear_rotation_probe():
    poses = [(0.0, 0.0, 0.0), (0.35, 0.125, 0.34), (0.7, 0.25, 0.34)]
    assert not rotation_scan_is_safe(front_scan(), 0.34)
    assert scan_pose_sweep_is_safe(front_scan(), poses, forward_only=True)
    assert scan_pose_sweep_is_safe(front_scan(), poses, front=0.75, forward_only=True)


def test_forward_mode_cannot_authorize_reverse_sideways_or_in_place_turn():
    for poses in ([(0.0, 0.0, 0.0), (-0.2, 0.0, 0.0)],
                  [(0.0, 0.0, 0.0), (0.0, 0.0, 0.2)],
                  [(0.0, 0.0, 0.0), (0.0, 0.2, 0.0)],
                  [(0.0, 0.0, 0.0), (0.7, 0.25, math.pi)],
                  [(0.0, 0.0, 0.0), (0.5, 0.0, 0.0), (0.4, 0.0, 0.0)]):
        assert not scan_pose_sweep_is_safe(front_scan(), poses, forward_only=True)


def test_forward_mode_still_rejects_front_obstacle_and_missing_front_rays():
    poses = [(0.0, 0.0, 0.0), (0.7, 0.0, 0.0)]
    message = front_scan()
    message.ranges[359] = 0.50
    assert not scan_pose_sweep_is_safe(message, poses, forward_only=True)
    message.ranges[359] = float('inf')
    assert not scan_pose_sweep_is_safe(message, poses, forward_only=True)


def test_obstacle_only_forward_check_does_not_authorize_blind_recovery():
    message = front_scan()
    message.ranges[359] = float('inf')
    poses = [(0.0, 0.0, 0.0), (0.08, 0.0, 0.0)]
    assert scan_pose_sweep_is_safe(
        message, poses, forward_only=True, require_observation=False)
    assert not scan_pose_sweep_is_safe(message, poses, forward_only=True)
    assert not scan_pose_sweep_is_safe(message, poses, require_observation=False)
