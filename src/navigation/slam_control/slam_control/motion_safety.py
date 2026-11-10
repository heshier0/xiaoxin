"""导航恢复与最终速度出口共用的激光扫掠检查，不依赖 ROS 执行器。"""

import math

import numpy as np


def scan_pose_sweep_is_safe(scan, poses, *, front=0.42507, rear=-0.29723,
                            half_width=0.352805, laser_x=0.29374,
                            laser_y=-0.003, laser_yaw=0.0, flip_y=True,
                            forward_only=False, require_observation=True):
    """检查扫掠实测障碍；恢复路径、探测和倒退另要求外缘有效观测。"""
    if scan is None or not poses:
        return False
    if (not require_observation and not forward_only and
            any(abs(x) > 1e-6 or abs(y) > 1e-6 for x, y, _ in poses)):
        return False
    values = (scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max)
    if (not all(math.isfinite(v) for v in values) or len(scan.ranges) < 100 or
            scan.angle_increment == 0 or not 0 <= scan.range_min < scan.range_max or
            abs(scan.angle_increment) * (len(scan.ranges) - 1) > 2 * math.pi + 0.02):
        return False
    if not all(all(math.isfinite(v) for v in pose) for pose in poses):
        return False
    if forward_only:
        # 前进检查不能被用于原地旋转、后退或横移恢复。
        if (poses[-1][0] <= 1e-6 or any(p[0] < -0.02 or abs(p[2]) > 1.0 for p in poses) or
                any(b[0] < a[0] - 1e-4 for a, b in zip(poses, poses[1:]))):
            return False
        carrot = next((p for p in poses if math.hypot(p[0], p[1]) >= 0.6), poses[-1])
        if abs(math.atan2(carrot[1], carrot[0])) > 0.50:
            return False
    sampled = [poses[0]]
    for a, b in zip(poses, poses[1:]):
        delta_yaw = math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2]))
        steps = max(1, math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.02),
                    math.ceil(abs(delta_yaw) / 0.04))
        for i in range(1, steps + 1):
            sampled.append((a[0] + (b[0] - a[0]) * i / steps,
                            a[1] + (b[1] - a[1]) * i / steps,
                            a[2] + delta_yaw * i / steps))
    lc, ls = math.cos(laser_yaw), math.sin(laser_yaw)
    rectangles = [(x, y, math.cos(yaw), math.sin(yaw)) for x, y, yaw in sampled]
    # 使用已有 NumPy 做逐射线检查，避免安全回调中的 Python 双重循环占满 CPU。
    distances = np.asarray(scan.ranges, dtype=float)
    ray_angles = scan.angle_min + np.arange(len(distances)) * scan.angle_increment
    lx, ly = np.cos(ray_angles), np.sin(ray_angles)
    if flip_y:
        ly = -ly
    vx, vy = lc * lx - ls * ly, ls * lx + lc * ly
    valid = np.isfinite(distances) & (distances >= scan.range_min) & (distances <= scan.range_max)
    if not require_observation and np.count_nonzero(valid) < 100:
        return False
    for x, y, c, s in rectangles:
        ox, oy = laser_x - x, laser_y - y
        near, far = np.zeros(len(distances)), np.full(len(distances), np.inf)
        for position, velocity, low, high in (
                (c * ox + s * oy, c * vx + s * vy, rear, front),
                (-s * ox + c * oy, -s * vx + c * vy, -half_width, half_width)):
            parallel = np.abs(velocity) < 1e-10
            a = np.divide(low - position, velocity, out=np.full(len(distances), -np.inf), where=~parallel)
            b = np.divide(high - position, velocity, out=np.full(len(distances), np.inf), where=~parallel)
            near, far = np.maximum(near, np.minimum(a, b)), np.minimum(far, np.maximum(a, b))
            if not low <= position <= high:
                far[parallel] = -np.inf
        intersects = far >= near
        if np.any(intersects & valid & (distances >= near) & (distances <= far)):
            return False
        # 日常前进沿用碰撞链的观测策略；稀疏空槽不作空闲距离或障碍。
        if not require_observation:
            continue
        endpoint = np.where(intersects, far, 0.0)
        px, py = laser_x + endpoint * vx, laser_y + endpoint * vy
        needs_observation = intersects & ((px < rear) | (px > front) | (np.abs(py) > half_width))
        if forward_only:
            needs_observation &= px >= front
        if np.any(needs_observation & (~valid | (distances < far + 0.02))):
            return False

    if not require_observation:
        return True

    def observed(px, py):
        # 起始车体已占据的区域不要求透过车体观测；新进入的区域必须有有效距离。
        if rear <= px <= front and abs(py) <= half_width:
            return True
        if forward_only and px < front:
            return True
        dx, dy = px - laser_x, py - laser_y
        lx, ly = lc * dx + ls * dy, -ls * dx + lc * dy
        if flip_y:
            ly = -ly
        angle = math.atan2(ly, lx)
        span = scan.angle_increment * (len(scan.ranges) - 1)
        middle = scan.angle_min + span / 2
        angle += round((middle - angle) / (2 * math.pi)) * 2 * math.pi
        index = (angle - scan.angle_min) / scan.angle_increment
        circular = abs(scan.angle_increment) * len(scan.ranges) >= 2 * math.pi - 0.01
        if circular:
            index %= len(scan.ranges)
        elif not 0 <= index <= len(scan.ranges) - 1:
            return False
        needed = math.hypot(lx, ly) + 0.02
        for ray in {int(math.floor(index)) % len(scan.ranges), int(math.ceil(index)) % len(scan.ranges)}:
            distance = scan.ranges[ray]
            if not math.isfinite(distance) or not max(scan.range_min, needed) <= distance <= scan.range_max:
                return False
        return True

    corners = ((rear, -half_width), (front, -half_width),
               (front, half_width), (rear, half_width))
    for x, y, c, s in rectangles:
        for a, b in zip(corners, corners[1:] + corners[:1]):
            steps = max(1, math.ceil(math.hypot(b[0] - a[0], b[1] - a[1]) / 0.02))
            for i in range(steps + 1):
                px, py = a[0] + (b[0] - a[0]) * i / steps, a[1] + (b[1] - a[1]) * i / steps
                if not observed(x + c * px - s * py, y + s * px + c * py):
                    return False
    return True


def rotation_scan_is_safe(scan, angle, **geometry):
    """按小角度采样实际扫掠，允许只覆盖本次扫掠的传感器布局。"""
    if not math.isfinite(angle):
        return False
    steps = max(1, math.ceil(abs(angle) / 0.04))
    return scan_pose_sweep_is_safe(
        scan, [(0.0, 0.0, angle * i / steps) for i in range(steps + 1)], **geometry)
