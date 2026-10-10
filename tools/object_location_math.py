"""Geometry and map-tag lookup used by tools/upper_object_locator.py."""

from __future__ import annotations

import math


def pixel_to_camera_point(u, v, depth_m, fx, fy, cx, cy):
    """Project one aligned-depth pixel into the camera optical frame."""
    if depth_m <= 0.0 or fx <= 0.0 or fy <= 0.0:
        raise ValueError('depth and focal lengths must be positive')
    return (
        (float(u) - float(cx)) * float(depth_m) / float(fx),
        (float(v) - float(cy)) * float(depth_m) / float(fy),
        float(depth_m),
    )


def transform_camera_point(point, transform):
    """Transform an optical-frame point with a map-to-camera pose."""
    translation = transform.get('translation', transform)
    try:
        tx = float(translation['x'])
        ty = float(translation['y'])
        tz = float(translation['z'])
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError('map_to_camera needs translation x, y, z') from error
    rotation = transform.get('rotation')
    if isinstance(rotation, dict):
        try:
            qx, qy, qz, qw = (
                float(rotation[key]) for key in ('x', 'y', 'z', 'w'))
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError('rotation quaternion needs x, y, z, w') from error
        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if norm == 0.0:
            raise ValueError('rotation quaternion must not be zero')
        qx, qy, qz, qw = (value / norm for value in (qx, qy, qz, qw))
        matrix = (
            (1 - 2 * (qy * qy + qz * qz),
             2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)),
            (2 * (qx * qy + qz * qw),
             1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)),
            (2 * (qx * qz - qy * qw),
             2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)),
        )
    else:
        try:
            roll = float(transform.get('roll', 0.0))
            pitch = float(transform.get('pitch', 0.0))
            yaw = float(transform.get('yaw', 0.0))
        except (TypeError, ValueError) as error:
            raise ValueError(
                'map_to_camera roll, pitch, yaw must be numbers') from error
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)
        matrix = (
            (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr),
        )
    px, py, pz = (float(value) for value in point)
    return tuple(
        origin + sum(row[index] * (px, py, pz)[index] for index in range(3))
        for origin, row in zip((tx, ty, tz), matrix))


def direction_from_tag(forward_m, left_m):
    """Name an object's direction in a tag's local forward-left frame."""
    bearing_deg = math.degrees(math.atan2(left_m, forward_m))
    names = (
        ('front', '前方'), ('front_left', '左前方'), ('left', '左侧'),
        ('back_left', '左后方'), ('back', '后方'), ('back_right', '右后方'),
        ('right', '右侧'), ('front_right', '右前方'),
    )
    index = int(math.floor((bearing_deg + 22.5) / 45.0)) % 8
    name, name_cn = names[index]
    return name, name_cn, bearing_deg


def nearest_tag_report(points, object_x, object_y):
    """Return the closest reachable map tag and the object's local offset."""
    valid_points = []
    for point in points:
        try:
            if not point.get('reachable', True):
                continue
            valid_points.append((
                str(point['tag']), float(point['x']), float(point['y']),
                float(point.get('theta', 0.0)), point,
            ))
        except (KeyError, TypeError, ValueError):
            continue
    if not valid_points:
        raise ValueError('map contains no reachable tag points')

    tag, tag_x, tag_y, tag_theta, source = min(
        valid_points,
        key=lambda item: math.hypot(
            float(object_x) - item[1], float(object_y) - item[2]),
    )
    dx, dy = float(object_x) - tag_x, float(object_y) - tag_y
    forward_m = math.cos(tag_theta) * dx + math.sin(tag_theta) * dy
    left_m = -math.sin(tag_theta) * dx + math.cos(tag_theta) * dy
    direction, direction_cn, bearing_deg = direction_from_tag(
        forward_m, left_m)
    return {
        'tag': tag,
        'tag_pose': {'x': tag_x, 'y': tag_y, 'theta': tag_theta},
        'tag_source': source,
        'distance_from_tag_m': math.hypot(dx, dy),
        'direction_from_tag': direction,
        'direction_from_tag_cn': direction_cn,
        'bearing_from_tag_deg': bearing_deg,
        'forward_offset_m': forward_m,
        'left_offset_m': left_m,
    }
