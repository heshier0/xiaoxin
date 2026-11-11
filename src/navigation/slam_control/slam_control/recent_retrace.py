"""近期直行轨迹只提供有限回退依据，不声称补齐后方感知。"""

from collections import deque
import math


def relative_pose(origin, pose):
    dx, dy = pose[0] - origin[0], pose[1] - origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return (c * dx + s * dy, -s * dx + c * dy,
            math.atan2(math.sin(pose[2] - origin[2]), math.cos(pose[2] - origin[2])))


class RecentForwardTrail:
    def __init__(self):
        self.samples = deque(maxlen=6000)

    def observe(self, msg, now, wall_time):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = (p.x, p.y, q.x, q.y, q.z, q.w)
        if (not all(math.isfinite(v) for v in values) or
                abs(sum(v * v for v in values[2:]) - 1.0) > 0.05 or
                not -0.05 <= wall_time - stamp <= 0.35):
            self.samples.clear()
            return
        pose = (p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y),
                                    1 - 2 * (q.y * q.y + q.z * q.z)))
        frame = (msg.header.frame_id, msg.child_frame_id)
        if self.samples:
            previous = self.samples[-1]
            dx, dy, yaw = relative_pose(previous[1], pose)
            if (frame != previous[2] or not 0 < now - previous[0] <= 0.5 or
                    math.hypot(dx, dy) > 0.10 or dx < -0.005 or abs(yaw) > 0.15):
                self.samples.clear()
        self.samples.append((now, pose, frame))
        while self.samples and now - self.samples[0][0] > 90.0:
            self.samples.popleft()

    def corridor(self, now):
        if not self.samples or not 0 <= now - self.samples[-1][0] <= 0.35:
            return None
        origin = self.samples[-1][1]
        distance = 0.0
        for stamp, pose, _ in reversed(self.samples):
            x, y, yaw = relative_pose(origin, pose)
            if (now - stamp > 90.0 or abs(y) > 0.025 or abs(yaw) > 0.08 or
                    x > 0.015 or -x < distance - 0.015):
                break
            distance = max(distance, -x)
            if distance >= 0.28:
                break
        # 预留停车余量，不能退到轨迹证据的末端之外。
        distance = min(0.25, distance - 0.03)
        return (origin, distance) if distance >= 0.10 else None


def retrace_progress(corridor, pose):
    x, y, yaw = relative_pose(corridor[0], pose)
    if x > 0.02 or abs(y) > 0.035 or abs(yaw) > 0.08:
        return None
    return -x
