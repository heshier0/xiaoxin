"""导航恢复与最终速度出口共用的激光扫掠检查，不依赖 ROS 执行器。"""

import math

import numpy as np

BODY_BOUNDS = (0.37007, -0.24223, 0.297805)
FOOTPRINT_PADDING = 0.025
FOOTPRINT_FRONT = BODY_BOUNDS[0] + FOOTPRINT_PADDING
FOOTPRINT_REAR = BODY_BOUNDS[1] - FOOTPRINT_PADDING
FOOTPRINT_HALF_WIDTH = BODY_BOUNDS[2] + FOOTPRINT_PADDING
ROTATION_PREDICTION_TIME = 0.8
ROTATION_MIN_PREDICTION_ANGLE = 0.18


def rotation_sweep_angle(angular_z, turn=0.0, *, prediction_time=ROTATION_PREDICTION_TIME,
                         min_prediction_angle=ROTATION_MIN_PREDICTION_ANGLE):
    """检查目标转弧与速度预测窗口的并集，不重复叠加两段转角。"""
    if (not all(math.isfinite(v) for v in (angular_z, turn, prediction_time, min_prediction_angle))
            or prediction_time <= 0 or min_prediction_angle < 0 or angular_z * turn < 0):
        return float('nan')
    if angular_z == 0 and turn == 0:
        return 0.0
    return math.copysign(max(abs(turn), min_prediction_angle,
                             abs(angular_z) * prediction_time), turn or angular_z)


def external_scan_ranges(scan, *, body_bounds, laser_x, laser_y, laser_yaw=0.0, flip_y=True):
    """仅清除起始实体轮廓内的回波，保留安全边距和外部细障碍。"""
    ranges = np.asarray(scan.ranges, dtype=float)
    angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
    valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges <= scan.range_max)
    measured = np.where(valid, ranges, 0.0)
    x, y = measured * np.cos(angles), measured * np.sin(angles)
    if flip_y:
        y = -y
    c, s = math.cos(laser_yaw), math.sin(laser_yaw)
    px, py = laser_x + c * x - s * y, laser_y + s * x + c * y
    front, rear, half_width = body_bounds
    inside = ((px > rear) & (px < front) & (np.abs(py) < half_width) &
              valid)
    return np.where(inside, np.inf, ranges).tolist()


def scan_pose_sweep_is_safe(scan, poses, *, front=FOOTPRINT_FRONT, rear=FOOTPRINT_REAR,
                            half_width=FOOTPRINT_HALF_WIDTH, laser_x=0.29374,
                            laser_y=-0.003, laser_yaw=0.0, flip_y=True,
                            forward_only=False, require_observation=True,
                            body_bounds=BODY_BOUNDS,
                            retrace_only=False, diagnostics=None):
    """检查扫掠实测障碍；恢复路径、探测和倒退另要求外缘有效观测。"""
    if diagnostics is not None:
        diagnostics.clear()
        diagnostics.update(code='safe', frame='base_link',
                           footprint=[front, rear, half_width], body_bounds=list(body_bounds),
                           require_observation=require_observation)

    def reject(code, **details):
        if diagnostics is not None:
            diagnostics.update(code=code, **details)
        return False

    if scan is None or not poses:
        return reject('scan_or_sweep_missing')
    if retrace_only and (require_observation or forward_only or
            any(not -0.30 <= x <= 0 or abs(y) > 1e-6 or abs(yaw) > 1e-6
                for x, y, yaw in poses) or
            any(b[0] > a[0] for a, b in zip(poses, poses[1:]))):
        return reject('invalid_retrace_sweep')
    if (not require_observation and not forward_only and not retrace_only and
            any(abs(x) > 1e-6 or abs(y) > 1e-6 for x, y, _ in poses)):
        return reject('unobserved_translation_forbidden')
    values = (scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max)
    if (not all(math.isfinite(v) for v in values) or len(scan.ranges) < 100 or
            scan.angle_increment == 0 or not 0 <= scan.range_min < scan.range_max or
            abs(scan.angle_increment) * (len(scan.ranges) - 1) > 2 * math.pi + 0.02):
        return reject('invalid_scan_geometry')
    if not all(all(math.isfinite(v) for v in pose) for pose in poses):
        return reject('nonfinite_sweep_pose')
    if forward_only:
        # 前进检查不能被用于原地旋转、后退或横移恢复。
        if (poses[-1][0] <= 1e-6 or any(p[0] < -0.02 or abs(p[2]) > 1.0 for p in poses) or
                any(b[0] < a[0] - 1e-4 for a, b in zip(poses, poses[1:]))):
            return reject('invalid_forward_sweep')
        carrot = next((p for p in poses if math.hypot(p[0], p[1]) >= 0.6), poses[-1])
        if abs(math.atan2(carrot[1], carrot[0])) > 0.50:
            return reject('forward_bearing_out_of_bounds')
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
    body_front, body_rear, body_half_width = body_bounds
    if (not all(math.isfinite(v) for v in body_bounds) or
            body_rear >= body_front or body_half_width <= 0):
        return reject('invalid_body_bounds')
    measured = np.where(valid, distances, 0.0)
    points_x, points_y = laser_x + measured * vx, laser_y + measured * vy
    # 与代价地图足迹清除一致：起始实体轮廓内的回波不当作外部碰撞点。
    # 仍保留原始射线用于下方观测覆盖验证，不能据此证明车体后方空闲。
    inside_body = ((points_x > body_rear) & (points_x < body_front) &
                   (np.abs(points_y) < body_half_width))
    obstacles = valid & ~inside_body
    if not require_observation and np.count_nonzero(obstacles) < 100:
        return reject('insufficient_external_returns', external_returns=int(np.count_nonzero(obstacles)),
                      required_returns=100)
    initial_padding = ((points_x >= rear) & (points_x <= front) &
                       (np.abs(points_y) <= half_width))

    def body_clearance(px, py):
        dx = np.maximum(np.maximum(body_rear - px, px - body_front), 0.0)
        dy = np.maximum(np.abs(py) - body_half_width, 0.0)
        return np.hypot(dx, dy)

    initial_clearance = body_clearance(points_x, points_y)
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
        collision_points = obstacles
        if not require_observation:
            # 已侵入安全边距但尚未接触实体的点，只允许保持或增大间距的离开动作。
            # 新进入扫掠区域的障碍仍使用完整安全边距；朝障碍靠近仍停车。
            relative_x = c * (points_x - x) + s * (points_y - y)
            relative_y = -s * (points_x - x) + c * (points_y - y)
            clearance = body_clearance(relative_x, relative_y)
            escaping = initial_padding & (clearance > 0.0) & (
                clearance >= initial_clearance - 1e-6)
            collision_points = obstacles & ~escaping
        occupied = intersects & collision_points & (distances >= near) & (distances <= far)
        if np.any(occupied):
            if diagnostics is None:
                return False
            ray = int(np.flatnonzero(occupied)[0])
            return reject('sweep_obstacle', ray_index=ray, range_m=float(distances[ray]),
                          obstacle_xy=[float(points_x[ray]), float(points_y[ray])],
                          sweep_pose=[x, y, math.atan2(s, c)])
        # 日常前进沿用碰撞链的观测策略；稀疏空槽不作空闲距离或障碍。
        if not require_observation:
            continue
        endpoint = np.where(intersects, far, 0.0)
        px, py = laser_x + endpoint * vx, laser_y + endpoint * vy
        needs_observation = intersects & ((px < rear) | (px > front) | (np.abs(py) > half_width))
        if forward_only:
            needs_observation &= px >= front
        missing = needs_observation & (~valid | (distances < far + 0.02))
        if np.any(missing):
            if diagnostics is None:
                return False
            ray = int(np.flatnonzero(missing)[0])
            return reject('sweep_unobserved', ray_index=ray,
                          range_m=float(distances[ray]) if valid[ray] else None,
                          required_range_m=float(far[ray] + 0.02),
                          sweep_pose=[x, y, math.atan2(s, c)])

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
                    return reject('sweep_boundary_unobserved',
                                  boundary_xy=[x + c * px - s * py, y + s * px + c * py],
                                  sweep_pose=[x, y, math.atan2(s, c)])
    return True


def rotation_scan_is_safe(scan, angle, **geometry):
    """按小角度采样实际扫掠，允许只覆盖本次扫掠的传感器布局。"""
    if not math.isfinite(angle):
        return False
    steps = max(1, math.ceil(abs(angle) / 0.04))
    return scan_pose_sweep_is_safe(
        scan, [(0.0, 0.0, angle * i / steps) for i in range(steps + 1)], **geometry)


def forward_scan_is_safe(scan, linear_x, angular_z, prediction_time=0.8, **geometry):
    """最终出口和恢复共用相同的前进圆弧及实测障碍判据。"""
    if not all(math.isfinite(v) for v in (linear_x, angular_z, prediction_time)):
        return False
    if linear_x <= 0 or prediction_time <= 0:
        return False
    poses = []
    for step in range(5):
        elapsed = prediction_time * step / 4
        angle = angular_z * elapsed
        if abs(angular_z) < 1e-6:
            x, y = linear_x * elapsed, 0.0
        else:
            radius = linear_x / angular_z
            x, y = radius * math.sin(angle), radius * (1.0 - math.cos(angle))
        poses.append((x, y, angle))
    return scan_pose_sweep_is_safe(
        scan, poses, forward_only=True, require_observation=False, **geometry)
