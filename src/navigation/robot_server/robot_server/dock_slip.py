"""倒车打滑判定，以及充电未确认时的定位重锚范围。

里程计在涨、地图位姿和前方净空几乎不动时，轮子是在空转。
重锚以倒车开始时的地图位姿为中心，只允许激光在这段里程计位移附近收敛。
"""

import math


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


def reverse_motion_stalled(odom_travel, body_progress, elapsed, window):
    """里程计已走出死区，车体观测仍停在原地，并且持续达到窗口。"""
    if body_progress is None:
        return False
    if not all(math.isfinite(float(value)) for value in (
            odom_travel, body_progress, elapsed, window)):
        return False
    if float(elapsed) < float(window) or float(window) <= 0.0:
        return False
    return (
        float(odom_travel) >= REVERSE_SLIP_ODOM_MIN_M and
        float(body_progress) < REVERSE_SLIP_BODY_MIN_M)


def body_progress(map_start, map_now, laser_start, laser_now):
    """车体是否真的在动：地图位移，或前方障碍变远（正在后退离开）。"""
    progress = []
    if map_start is not None and map_now is not None:
        progress.append(math.hypot(
            float(map_now[0]) - float(map_start[0]),
            float(map_now[1]) - float(map_start[1])))
    if laser_start is not None and laser_now is not None:
        opening = float(laser_now) - float(laser_start)
        if opening > 0.0:
            progress.append(opening)
    if not progress or not all(math.isfinite(value) for value in progress):
        return None
    return max(progress)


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
