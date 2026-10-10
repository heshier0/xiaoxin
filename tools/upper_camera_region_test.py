#!/usr/bin/env python3
"""在一张已保存的深度图中选区并输出其地图/tag关系。"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

from object_location_math import (
    nearest_tag_report,
    pixel_to_camera_point,
    transform_camera_point,
)


def _load_json(path):
    with Path(path).open(encoding='utf-8') as file:
        return json.load(file)


def _parse_roi(value):
    try:
        roi = tuple(int(part.strip()) for part in value.split(','))
    except ValueError as error:
        raise ValueError('--roi must be x,y,width,height') from error
    if len(roi) != 4:
        raise ValueError('--roi must be x,y,width,height')
    return roi


def _preview(depth):
    valid = depth[np.isfinite(depth) & (depth > 0.05) & (depth < 10.0)]
    if valid.size == 0:
        raise ValueError('depth image has no valid values')
    low, high = np.percentile(valid, (1, 99))
    if high <= low:
        high = low + 1.0
    preview = np.clip((depth - low) * 255.0 / (high - low), 0, 255)
    return preview.astype(np.uint8)


def _select_roi(depth, roi):
    if roi is not None:
        return roi
    try:
        selected = cv2.selectROI(
            '选择深度图区域（回车确认，Esc取消）',
            _preview(depth), fromCenter=False, showCrosshair=True)
        cv2.destroyAllWindows()
    except cv2.error as error:
        raise ValueError(
            '当前环境没有图形界面，请使用 --roi x,y,width,height') from error
    selected = tuple(int(value) for value in selected)
    if selected[2] <= 0 or selected[3] <= 0:
        raise ValueError('没有选择有效区域')
    return selected


def _load_depth(path, scale):
    depth = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if depth is None or depth.ndim != 2:
        raise ValueError(
            '输入必须是单通道原始深度图（16UC1 PNG 或浮点米制图像）')
    if depth.dtype == np.uint16:
        return depth.astype(np.float32) * scale
    if np.issubdtype(depth.dtype, np.floating):
        return depth.astype(np.float32)
    raise ValueError('深度图必须是 16UC1 毫米值或浮点米值')


def _median_depth(depth, roi):
    x, y, width, height = roi
    pad_x, pad_y = max(1, width // 4), max(1, height // 4)
    crop = depth[y + pad_y:y + height - pad_y,
                 x + pad_x:x + width - pad_x]
    values = crop[np.isfinite(crop) & (crop > 0.05) & (crop < 10.0)]
    if values.size < 9:
        raise ValueError('所选区域有效深度像素少于 9 个')
    return float(np.median(values)), int(values.size)


def _intrinsics(metadata):
    try:
        values = metadata['camera_intrinsics']
        return tuple(float(values[key]) for key in ('fx', 'fy', 'cx', 'cy'))
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(
            'metadata.camera_intrinsics 必须包含 fx、fy、cx、cy') from error


def _base_xy(metadata):
    try:
        base = metadata['map_to_base']
        translation = base.get('translation', base)
        return float(translation['x']), float(translation['y'])
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError(
            'metadata.map_to_base 必须包含机器人地图 x、y') from error


def _round(value):
    if isinstance(value, float):
        return round(value, 3)
    if isinstance(value, dict):
        return {key: _round(item) for key, item in value.items()}
    return value


def locate(image_path, metadata, points, roi=None, depth_scale=0.001):
    """使用一张深度图和一个选区生成定位结果。"""
    depth = _load_depth(image_path, depth_scale)
    x, y, width, height = _select_roi(depth, roi)
    if (x < 0 or y < 0 or width <= 0 or height <= 0 or
            x + width > depth.shape[1] or y + height > depth.shape[0]):
        raise ValueError(
            f'区域 {(x, y, width, height)} 超出图像 '
            f'{depth.shape[1]}x{depth.shape[0]}')
    depth_m, valid_count = _median_depth(depth, (x, y, width, height))
    fx, fy, cx, cy = _intrinsics(metadata)
    camera_point = pixel_to_camera_point(
        x + width / 2.0, y + height / 2.0, depth_m, fx, fy, cx, cy)
    try:
        map_point = transform_camera_point(
            camera_point, metadata['map_to_camera'])
    except KeyError as error:
        raise ValueError(
            'metadata 必须包含拍照时刻的 map_to_camera') from error
    base_x, base_y = _base_xy(metadata)
    tag = nearest_tag_report(points, map_point[0], map_point[1])
    return _round({
        'status': 'success',
        'mode': 'manual_depth_image_region',
        'request_id': metadata.get('request_id'),
        'region_px': {
            'x': x, 'y': y, 'width': width, 'height': height},
        'depth_valid_pixels': valid_count,
        'object': {
            'range_from_camera_m': depth_m,
            'distance_from_robot_m': math.hypot(
                map_point[0] - base_x, map_point[1] - base_y),
            'camera_position': {
                'x': camera_point[0], 'y': camera_point[1],
                'z': camera_point[2]},
            'map_position': {
                'x': map_point[0], 'y': map_point[1], 'z': map_point[2]},
        },
        'nearest_tag': {
            key: value for key, value in tag.items() if key != 'tag_source'},
    })


def _arguments():
    parser = argparse.ArgumentParser(
        description='在一张深度图中选择区域并计算其地图/tag关系')
    parser.add_argument('--image', help='原始深度图 PNG')
    parser.add_argument('--metadata', help='拍照位姿和内参 JSON')
    parser.add_argument(
        '--capture-dir', help='capture_upper_camera.py 的输出目录')
    parser.add_argument('--map-file', required=True, help='任务点 JSON')
    parser.add_argument(
        '--roi', type=_parse_roi,
        help='区域 x,y,width,height；不提供时打开窗口手动框选')
    parser.add_argument('--depth-scale', type=float, default=0.001)
    return parser.parse_args()


def _input_files(args):
    if args.capture_dir:
        root = Path(args.capture_dir)
        return root / 'aligned_depth.png', root / 'metadata.json'
    if not args.image or not args.metadata:
        raise ValueError('--image 和 --metadata 必须同时提供，或使用 --capture-dir')
    return Path(args.image), Path(args.metadata)


def main():
    args = _arguments()
    try:
        image_path, metadata_path = _input_files(args)
        metadata = _load_json(metadata_path)
        points = _load_json(args.map_file).get('points', [])
        result = locate(
            image_path, metadata, points, args.roi, args.depth_scale)
    except (ValueError, OSError, cv2.error, json.JSONDecodeError) as error:
        print(json.dumps({
            'status': 'error', 'error': str(error)}, ensure_ascii=False))
        return 2
    print(json.dumps(result, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
