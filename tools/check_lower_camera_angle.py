#!/usr/bin/env python3
"""Estimate lower-camera roll/pitch from a flat floor and print a YAML value."""

import argparse
import collections
import math
import sys
import time

try:
    import numpy as np
except ImportError:
    print("ERROR: numpy is required.", file=sys.stderr)
    sys.exit(2)


DISTANCE_THRESHOLD = 0.015
MAX_RMS = 0.015
MAX_BELOW_FRACTION = 0.03
MIN_UP_COMPONENT = math.cos(math.radians(60.0))


def fit_ground(points, rng, expected_height=None, height_tolerance=0.04):
    """Fit an upward-facing supporting plane in an optical-frame point cloud."""
    if len(points) < 500:
        raise RuntimeError(f"not enough valid points ({len(points)})")

    if expected_height is None:
        min_height, max_height = 0.02, 0.50
    else:
        min_height = max(0.01, expected_height - height_tolerance)
        max_height = expected_height + height_tolerance

    # Bias samples toward the lower image region; final scoring still uses all points.
    sample_pool = points[points[:, 1] >= np.quantile(points[:, 1], 0.55)]
    best_mask = None
    best_count = 0

    for _ in range(350):
        sample = sample_pool[rng.choice(len(sample_pool), 3, replace=False)]
        normal = np.cross(sample[1] - sample[0], sample[2] - sample[0])
        norm = np.linalg.norm(normal)
        if norm < 1e-6:
            continue
        normal /= norm
        if normal[1] > 0.0:
            normal = -normal
        if -normal[1] < MIN_UP_COMPONENT:
            continue

        height = -float(np.dot(normal, sample[0]))
        if not min_height <= height <= max_height:
            continue

        signed = points @ normal + height
        if np.mean(signed < -2.0 * DISTANCE_THRESHOLD) > MAX_BELOW_FRACTION:
            continue
        mask = np.abs(signed) < DISTANCE_THRESHOLD
        count = int(mask.sum())
        if count > best_count:
            best_count = count
            best_mask = mask

    required = max(250, int(len(points) * 0.05))
    if best_mask is None or best_count < required:
        raise RuntimeError(
            f"floor not found (best inliers={best_count}, required={required})")

    for _ in range(2):
        inliers = points[best_mask]
        centroid = inliers.mean(axis=0)
        _, _, vh = np.linalg.svd(inliers - centroid, full_matrices=False)
        normal = vh[-1]
        if normal[1] > 0.0:
            normal = -normal
        height = -float(np.dot(normal, centroid))
        signed = points @ normal + height
        best_mask = np.abs(signed) < DISTANCE_THRESHOLD

    if -normal[1] < MIN_UP_COMPONENT:
        raise RuntimeError("refined plane is not floor-facing")
    if not min_height <= height <= max_height:
        raise RuntimeError(f"refined floor height is invalid ({height:.3f} m)")

    signed = points @ normal + height
    below_fraction = float(np.mean(signed < -2.0 * DISTANCE_THRESHOLD))
    if below_fraction > MAX_BELOW_FRACTION:
        raise RuntimeError(
            f"plane is not a supporting floor ({100.0 * below_fraction:.1f}% below)")

    inlier_count = int(best_mask.sum())
    if inlier_count < required:
        raise RuntimeError(
            f"too few refined floor points ({inlier_count}, required={required})")
    residuals = signed[best_mask]
    rms = float(np.sqrt(np.mean(residuals * residuals)))
    if rms > MAX_RMS:
        raise RuntimeError(f"floor fit RMS is too high ({1000.0 * rms:.1f} mm)")
    return normal, height, inlier_count / len(points), rms


def floor_angles(normal):
    """Return ROS camera_link roll/pitch in degrees from an optical-frame normal."""
    # Optical axes are x-right, y-down, z-forward. For ROS fixed-axis RPY:
    # n = [-sin(roll)cos(pitch), -cos(roll)cos(pitch), -sin(pitch)].
    roll = math.degrees(math.atan2(-normal[0], -normal[1]))
    pitch = math.degrees(
        math.atan2(-normal[2], math.hypot(normal[0], normal[1])))
    return roll, pitch


def cloud_xyz(message, rng, max_points=4000):
    fields = {field.name: field for field in message.fields}
    if not all(name in fields for name in ("x", "y", "z")):
        raise RuntimeError("PointCloud2 does not contain x/y/z fields")
    if any(fields[name].datatype != 7 for name in ("x", "y", "z")):
        raise RuntimeError("x/y/z fields must be FLOAT32")

    endian = ">" if message.is_bigendian else "<"
    dtype = np.dtype({
        "names": ["x", "y", "z"],
        "formats": [endian + "f4"] * 3,
        "offsets": [fields[name].offset for name in ("x", "y", "z")],
        "itemsize": message.point_step,
    })
    cloud = np.ndarray(
        (message.height, message.width),
        dtype=dtype,
        buffer=message.data,
        strides=(message.row_step, message.point_step),
    )
    points = np.column_stack(
        (cloud["x"].ravel(), cloud["y"].ravel(), cloud["z"].ravel()))
    distance = np.linalg.norm(points, axis=1)
    points = points[
        np.isfinite(points).all(axis=1) & (distance > 0.12) & (distance < 3.0)]
    if len(points) > max_points:
        points = points[rng.choice(len(points), max_points, replace=False)]
    return points.astype(np.float64, copy=False)


def robust_summary(results, requested_frames):
    """Reject frame outliers and return median roll, pitch and height."""
    values = np.array([[item[0], item[1], item[2]] for item in results])
    minimum = max(5, math.ceil(requested_frames * 0.5))
    if len(values) < minimum:
        raise RuntimeError(
            f"only {len(values)}/{requested_frames} frames found a valid floor; "
            f"need at least {minimum}")

    median = np.median(values, axis=0)
    mad = np.median(np.abs(values - median), axis=0)
    limits = np.maximum(np.array([1.0, 1.0, 0.010]), 4.5 * mad)
    keep = np.all(np.abs(values - median) <= limits, axis=1)
    filtered = values[keep]
    if len(filtered) < minimum:
        raise RuntimeError(
            f"only {len(filtered)}/{requested_frames} mutually consistent frames; "
            f"need at least {minimum}")

    median = np.median(filtered, axis=0)
    spread = np.ptp(filtered, axis=0)
    if spread[0] > 2.0 or spread[1] > 2.0 or spread[2] > 0.020:
        raise RuntimeError(
            "measurement is unstable: "
            f"roll span={spread[0]:.2f} deg, pitch span={spread[1]:.2f} deg, "
            f"height span={spread[2] * 1000.0:.1f} mm")
    return median, keep, spread


def synthetic_cloud(roll_deg, pitch_deg, height, rng):
    roll = math.radians(roll_deg)
    pitch = math.radians(pitch_deg)
    normal = np.array([
        -math.sin(roll) * math.cos(pitch),
        -math.cos(roll) * math.cos(pitch),
        -math.sin(pitch),
    ])
    x = rng.uniform(-1.0, 1.0, 3500)
    z = rng.uniform(0.2, 2.5, 3500)
    y = -(normal[0] * x + normal[2] * z + height) / normal[1]
    floor = np.column_stack((x, y, z))
    floor += rng.normal(0.0, 0.003, floor.shape)
    objects = floor[rng.choice(len(floor), 900, replace=False)]
    objects += rng.uniform(0.04, 0.50, (len(objects), 1)) * normal
    return np.vstack((floor, objects))


def self_test():
    rng = np.random.default_rng(7)
    for expected_roll, expected_pitch, expected_height in (
        (-26.36, 9.01, 0.089),
        (0.65, -3.95, 0.217),
    ):
        points = synthetic_cloud(
            expected_roll, expected_pitch, expected_height, rng)
        normal, height, _, _ = fit_ground(
            points, rng, expected_height, 0.03)
        roll, pitch = floor_angles(normal)
        assert abs(roll - expected_roll) < 0.3, (roll, expected_roll)
        assert abs(pitch - expected_pitch) < 0.3, (pitch, expected_pitch)
        assert abs(height - expected_height) < 0.01, (height, expected_height)

    results = [
        (-2.0 + 0.05 * index, 5.0 - 0.03 * index, 0.09 + 0.0002 * index)
        for index in range(12)
    ]
    results.append((25.0, -30.0, 0.30))
    median, keep, _ = robust_summary(results, 12)
    assert int(keep.sum()) == 12
    assert np.allclose(median, [-1.725, 4.835, 0.0911], atol=1e-6)
    print("SELF-TEST: PASS")


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "Fit the floor per frame and print camera_config.yaml RPY. "
            "Keep the robot stationary on a flat floor with the floor visible."))
    parser.add_argument(
        "--topic",
        default="/camera_lower/camera_lower/depth/color/points")
    parser.add_argument("--frames", type=int, default=20)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument(
        "--expected-height-m",
        type=float,
        help="measured lens-to-floor distance; strongly recommended")
    parser.add_argument("--height-tolerance-m", type=float, default=0.04)
    parser.add_argument(
        "--yaw-rad",
        type=float,
        default=0.0,
        help="yaw cannot be measured from a floor; value copied to YAML")
    parser.add_argument("--self-test", action="store_true")
    return parser.parse_args()


def main():
    args = parse_args()
    if args.self_test:
        self_test()
        return 0
    if args.frames < 5 or args.timeout <= 0.0:
        print("ERROR: --frames must be >= 5 and --timeout must be positive.",
              file=sys.stderr)
        return 2
    if (
        args.expected_height_m is not None and args.expected_height_m <= 0.0
    ) or args.height_tolerance_m <= 0.0:
        print("ERROR: height and height tolerance must be positive.",
              file=sys.stderr)
        return 2

    try:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import PointCloud2
    except ImportError as error:
        print(
            f"ERROR: {error}. Source ROS 2 first, for example: "
            "source /opt/ros/humble/setup.bash",
            file=sys.stderr)
        return 2

    clouds = []
    frame_id = ""
    callback_error = None
    sample_rng = np.random.default_rng(11)

    def on_cloud(message):
        nonlocal frame_id, callback_error
        if len(clouds) >= args.frames:
            return
        try:
            if "optical" not in message.header.frame_id.lower():
                raise RuntimeError(
                    f"expected an optical frame, got '{message.header.frame_id}'")
            clouds.append(cloud_xyz(message, sample_rng))
            frame_id = message.header.frame_id
        except RuntimeError as error:
            callback_error = error

    rclpy.init(args=[])
    node = rclpy.create_node("check_lower_camera_angle")
    subscription = node.create_subscription(
        PointCloud2, args.topic, on_cloud, qos_profile_sensor_data)
    deadline = time.monotonic() + args.timeout
    try:
        while len(clouds) < args.frames and callback_error is None:
            if time.monotonic() >= deadline:
                break
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_subscription(subscription)
        node.destroy_node()
        rclpy.shutdown()

    if callback_error is not None:
        print(f"ERROR: {callback_error}", file=sys.stderr)
        return 2
    if len(clouds) < 5:
        print(
            f"ERROR: received only {len(clouds)} frame(s) from {args.topic}.",
            file=sys.stderr)
        return 2

    results = []
    rejected = collections.Counter()
    fit_rng = np.random.default_rng(7)
    for points in clouds:
        try:
            normal, height, ratio, rms = fit_ground(
                points,
                fit_rng,
                args.expected_height_m,
                args.height_tolerance_m,
            )
            roll, pitch = floor_angles(normal)
            results.append((roll, pitch, height, ratio, rms))
        except RuntimeError as error:
            rejected[str(error)] += 1

    try:
        median, keep, spread = robust_summary(results, args.frames)
    except RuntimeError as error:
        print(f"ERROR: {error}", file=sys.stderr)
        if rejected:
            reason, count = rejected.most_common(1)[0]
            print(f"Most common rejection ({count} frame(s)): {reason}",
                  file=sys.stderr)
        return 2

    roll_deg, pitch_deg, height = median
    roll_rad = math.radians(roll_deg)
    pitch_rad = math.radians(pitch_deg)
    accepted_results = np.array(results)[keep]
    mean_ratio = 100.0 * float(np.mean(accepted_results[:, 3]))
    mean_rms = 1000.0 * float(np.mean(accepted_results[:, 4]))

    print(f"topic:             {args.topic}")
    print(f"frame:             {frame_id}")
    print(f"accepted frames:   {int(keep.sum())}/{len(clouds)}")
    print(f"floor inliers:     {mean_ratio:.1f}% mean")
    print(f"fit RMS:           {mean_rms:.1f} mm mean")
    print(f"camera height:     {height:.3f} m")
    print(
        f"roll:              {roll_deg:+.2f} deg "
        f"(span {spread[0]:.2f} deg)")
    print(
        f"pitch:             {pitch_deg:+.2f} deg "
        f"(span {spread[1]:.2f} deg, +down/-up)")
    print("yaw:               not observable from a flat floor")
    if args.expected_height_m is None:
        print(
            "WARNING: rerun with --expected-height-m for stronger floor validation.")
    print("\nCOPY INTO camera_config.yaml:")
    print(f"      rpy: [{roll_rad:.6f}, {pitch_rad:.6f}, {args.yaw_rad:.6f}]")
    print("# camera height validates the floor; do not copy it into xyz.z.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
