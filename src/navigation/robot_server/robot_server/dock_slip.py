"""倒车独立激光观测与未确认充电时的定位约束。"""

import math

import numpy as np
from scipy.spatial import cKDTree


REVERSE_SLIP_ODOM_MIN_M = 0.08
REVERSE_SLIP_BODY_MIN_M = 0.05
REANCHOR_XY_STD_MIN_M = 0.20
REANCHOR_XY_STD_MAX_M = 1.20
REANCHOR_YAW_STD_MIN_RAD = 0.12
REANCHOR_YAW_STD_MAX_RAD = 0.80
REANCHOR_FORWARD_MARGIN_M = 0.15
REANCHOR_LATERAL_LIMIT_M = 0.20
REANCHOR_YAW_LIMIT_RAD = 0.40


def normalize_angle(angle):
    return math.atan2(math.sin(float(angle)), math.cos(float(angle)))


def scan_landmarks(scan):
    """只取车体外稳定量程，保留雷达坐标系，比较同一传感器的两帧。"""
    r = np.asarray(scan.ranges, dtype=float)
    angle = scan.angle_min + np.arange(r.size) * scan.angle_increment
    valid = np.isfinite(r) & (r >= max(.55, scan.range_min)) & (r < min(8., scan.range_max))
    angle, r = angle[valid], r[valid]
    if r.size < 100 or not np.isfinite(angle).all():
        return None
    # 左右侧和前方都要有回波，单面墙无法确定沿墙位置。
    if any(np.count_nonzero(section) < 15 for section in
           (angle < -.6, abs(angle) <= .6, angle > .6)):
        return None
    return np.column_stack((r * np.cos(angle), r * np.sin(angle)))


def scans_coincide(reference, current, *, check_distance):
    """双向最近邻核对，并拒绝平移后同样吻合的退化观测。"""
    if reference is None or current is None:
        return False
    tree = cKDTree(reference)
    def overlap(points):
        return float(np.mean(tree.query(points, distance_upper_bound=.07)[0] < .07))
    score = overlap(current)
    if score < .80 or np.mean(cKDTree(current).query(reference)[0] < .07) < .80:
        return False
    for dx, dy in ((check_distance, 0.), (-check_distance, 0.),
                   (0., check_distance), (0., -check_distance)):
        if overlap(current + (dx, dy)) > score - .10:
            return False
    return True


def odom_body_motion(odom_start, odom_end):
    """把里程计增量变到起点车体坐标。返回 (前向, 左向, 航向增量, 行程)。"""
    dx = float(odom_end[0]) - float(odom_start[0])
    dy = float(odom_end[1]) - float(odom_start[1])
    dyaw = normalize_angle(float(odom_end[2]) - float(odom_start[2]))
    cos0 = math.cos(float(odom_start[2]))
    sin0 = math.sin(float(odom_start[2]))
    forward = cos0 * dx + sin0 * dy
    lateral = -sin0 * dx + cos0 * dy
    return forward, lateral, dyaw, math.hypot(forward, lateral)


def failed_dock_prior(map_pose, odom_start, odom_end):
    """重锚中心用倒车前地图位姿，不确定度覆盖之后的里程计行程。"""
    _forward, _lateral, dyaw, travel = odom_body_motion(odom_start, odom_end)
    travel = max(0.0, float(travel))
    return {
        'x': float(map_pose[0]),
        'y': float(map_pose[1]),
        'yaw': normalize_angle(map_pose[2]),
        'xy_std': min(REANCHOR_XY_STD_MAX_M, max(REANCHOR_XY_STD_MIN_M, travel)),
        'yaw_std': min(
            REANCHOR_YAW_STD_MAX_RAD,
            max(REANCHOR_YAW_STD_MIN_RAD, abs(dyaw))),
        'travel': travel,
        'dyaw': dyaw,
    }


def pose_within_slip_corridor(map_pose, pose, travel, dyaw):
    """收敛结果必须落在倒车前位姿沿里程计行程展开的走廊里。"""
    values = (*map_pose, *pose, travel, dyaw)
    if not all(math.isfinite(float(value)) for value in values):
        return False
    dx = float(pose[0]) - float(map_pose[0])
    dy = float(pose[1]) - float(map_pose[1])
    cos_yaw = math.cos(float(map_pose[2]))
    sin_yaw = math.sin(float(map_pose[2]))
    forward = cos_yaw * dx + sin_yaw * dy
    lateral = -sin_yaw * dx + cos_yaw * dy
    if forward > REANCHOR_FORWARD_MARGIN_M:
        return False
    if forward < -(float(travel) + REANCHOR_FORWARD_MARGIN_M):
        return False
    if abs(lateral) > REANCHOR_LATERAL_LIMIT_M:
        return False
    yaw_error = min(
        abs(normalize_angle(float(pose[2]) - float(map_pose[2]))),
        abs(normalize_angle(float(pose[2]) - (float(map_pose[2]) + float(dyaw)))))
    return yaw_error <= REANCHOR_YAW_LIMIT_RAD
