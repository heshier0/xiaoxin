"""固定距离脱困使用当前里程计，不再依赖历史直行走廊。"""
import math

MAX_BACKUP_DISTANCE = 0.10
BACKUP_SPEED = 0.04
BACKUP_RESET_DISTANCE = 0.25


def relative_pose(origin, pose):
    dx, dy = pose[0] - origin[0], pose[1] - origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return (c * dx + s * dy, -s * dx + c * dy,
            math.atan2(math.sin(pose[2] - origin[2]), math.cos(pose[2] - origin[2])))


def odometry_sample(msg, now, wall_time):
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    values = (p.x, p.y, q.x, q.y, q.z, q.w)
    if (not all(math.isfinite(v) for v in values) or
            abs(sum(v * v for v in values[2:]) - 1.0) > 0.05 or
            not -0.05 <= wall_time - stamp <= 0.35):
        return None
    pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y),
                                1 - 2 * (q.y * q.y + q.z * q.z)))
    return now, pose, (msg.header.frame_id, msg.child_frame_id)


def retrace_progress(corridor, pose):
    x, y, yaw = relative_pose(corridor[0], pose)
    if x > 0.02 or abs(y) > 0.035 or abs(yaw) > 0.08:
        return None
    return -x
