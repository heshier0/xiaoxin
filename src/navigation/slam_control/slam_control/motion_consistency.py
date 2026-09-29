"""Small, ROS-independent helpers for motion-direction consistency checks."""

import math


def motion_sign(value, threshold=0.0):
    """Return -1, 0, +1 after applying a dead-band threshold."""
    value = float(value)
    threshold = abs(float(threshold))
    if value > threshold:
        return 1
    if value < -threshold:
        return -1
    return 0


def directions_disagree(command_vx, measured_vx, command_threshold, measured_threshold):
    """Return True only when both values are significant and signs oppose."""
    command_sign = motion_sign(command_vx, command_threshold)
    measured_sign = motion_sign(measured_vx, measured_threshold)
    return command_sign != 0 and measured_sign != 0 and command_sign != measured_sign


def signed_longitudinal_displacement(start_x, start_y, start_yaw, x, y):
    """Project world-frame displacement onto the starting robot forward axis.

    Positive means movement in the robot's starting forward direction; negative
    means reverse movement.  This is intentionally signed, unlike hypot().
    """
    dx = float(x) - float(start_x)
    dy = float(y) - float(start_y)
    yaw = float(start_yaw)
    return dx * math.cos(yaw) + dy * math.sin(yaw)
