#!/usr/bin/env python3
"""Detect one RGB-D object file and locate it in a navigation map."""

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


class Detector:
    """Small HSV or YOLOv8-style ONNX object detector."""

    def __init__(self, args):
        self.mode = args.detector
        self.target_label = args.target_label
        self.confidence = args.confidence_threshold
        self.labels = [
            label.strip() for label in args.labels.split(',') if label.strip()]
        self.hsv_lower = np.array(_triple(args.hsv_lower), dtype=np.uint8)
        self.hsv_upper = np.array(_triple(args.hsv_upper), dtype=np.uint8)
        self.min_area_px = args.min_area_px
        self.net = None
        if self.mode == 'onnx':
            if not args.model:
                raise ValueError('--model is required when --detector onnx')
            self.net = cv2.dnn.readNetFromONNX(args.model)

    def detect(self, image, target_label):
        """Return x, y, width, height, confidence, label for one target."""
        if self.mode == 'onnx':
            return self._detect_onnx(image, target_label)
        return self._detect_hsv(image, target_label)

    def _detect_hsv(self, image, target_label):
        mask = cv2.inRange(
            cv2.cvtColor(image, cv2.COLOR_BGR2HSV),
            self.hsv_lower, self.hsv_upper)
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        contour = max(contours, key=cv2.contourArea)
        if cv2.contourArea(contour) < self.min_area_px:
            return None
        x, y, width, height = cv2.boundingRect(contour)
        return x, y, width, height, 1.0, target_label or 'hsv_target'

    def _detect_onnx(self, image, target_label):
        height, width = image.shape[:2]
        input_size = 640
        self.net.setInput(cv2.dnn.blobFromImage(
            image, 1.0 / 255.0, (input_size, input_size), swapRB=True))
        output = np.squeeze(self.net.forward())
        if output.ndim != 2:
            raise ValueError(f'unsupported ONNX output shape {output.shape}')
        predictions = output.T if output.shape[0] < output.shape[1] else output
        candidates = []
        for prediction in predictions:
            if len(prediction) < 6:
                continue
            class_id = int(np.argmax(prediction[4:]))
            confidence = float(prediction[4 + class_id])
            label = (self.labels[class_id] if class_id < len(self.labels)
                     else str(class_id))
            if (confidence < self.confidence or
                    (target_label and label != target_label)):
                continue
            cx, cy, box_w, box_h = prediction[:4] * np.array(
                [width / input_size, height / input_size,
                 width / input_size, height / input_size])
            candidates.append((
                confidence, int(cx - box_w / 2), int(cy - box_h / 2),
                int(box_w), int(box_h), label))
        if not candidates:
            return None
        confidence, x, y, box_w, box_h, label = max(candidates)
        return x, y, box_w, box_h, confidence, label


def _triple(text):
    try:
        values = tuple(int(value) for value in text.split(','))
    except ValueError as error:
        raise ValueError(
            'HSV values must be comma-separated integers') from error
    if len(values) != 3 or any(value < 0 or value > 255 for value in values):
        raise ValueError(
            'HSV values must contain three integers from 0 to 255')
    return values


def _load_json(path):
    with Path(path).open(encoding='utf-8') as file:
        return json.load(file)


def _load_depth(path, scale):
    depth = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
    if depth is None or depth.ndim != 2:
        raise ValueError('depth must be a single-channel lossless image')
    if depth.dtype == np.uint16:
        return depth.astype(np.float32) * scale
    if np.issubdtype(depth.dtype, np.floating):
        return depth.astype(np.float32)
    raise ValueError(
        'depth must be 16-bit PNG in millimetres or float metres')


def _median_depth_m(depth, x, y, width, height):
    pad_x, pad_y = max(1, width // 4), max(1, height // 4)
    crop = depth[max(0, y + pad_y):y + height - pad_y,
                 max(0, x + pad_x):x + width - pad_x]
    values = crop[np.isfinite(crop) & (crop > 0.05) & (crop < 10.0)]
    if values.size < 9:
        raise ValueError('object has insufficient valid depth pixels')
    return float(np.median(values))


def _camera_intrinsics(metadata):
    try:
        intrinsics = metadata['camera_intrinsics']
        return tuple(
            float(intrinsics[key]) for key in ('fx', 'fy', 'cx', 'cy'))
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError('camera_intrinsics needs fx, fy, cx, cy') from error


def _base_xy(metadata):
    try:
        base = metadata['map_to_base']
        translation = base.get('translation', base)
        return float(translation['x']), float(translation['y'])
    except (KeyError, TypeError, ValueError) as error:
        raise ValueError('map_to_base needs x and y') from error


def _round(value):
    if isinstance(value, float):
        return round(value, 3)
    if isinstance(value, dict):
        return {key: _round(item) for key, item in value.items()}
    return value


def locate(color_path, depth_path, metadata, points, detector,
           depth_scale=0.001):
    """Detect the configured object and return its map/tag location report."""
    color = cv2.imread(str(color_path), cv2.IMREAD_COLOR)
    if color is None:
        raise ValueError('color image could not be decoded')
    depth = _load_depth(depth_path, depth_scale)
    if color.shape[:2] != depth.shape:
        raise ValueError(
            'color and aligned depth images must have equal dimensions')
    target_label = metadata.get('target_label') or detector.target_label
    detected = detector.detect(color, target_label)
    if detected is None:
        raise ValueError('configured target was not detected')
    x, y, width, height, confidence, label = detected
    depth_m = _median_depth_m(depth, x, y, width, height)
    fx, fy, cx, cy = _camera_intrinsics(metadata)
    camera_point = pixel_to_camera_point(
        x + width / 2.0, y + height / 2.0, depth_m, fx, fy, cx, cy)
    try:
        map_point = transform_camera_point(
            camera_point, metadata['map_to_camera'])
    except KeyError as error:
        raise ValueError(
            'metadata needs map_to_camera at image timestamp') from error
    base_x, base_y = _base_xy(metadata)
    tag = nearest_tag_report(points, map_point[0], map_point[1])
    return _round({
        'status': 'success',
        'request_id': metadata.get('request_id'),
        'object': {
            'label': label,
            'confidence': confidence,
            'bbox_px': {'x': x, 'y': y, 'width': width, 'height': height},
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
        description=(
            'Detect one aligned RGB-D image and report its map position'))
    parser.add_argument(
        '--color', required=True, help='RGB image, JPG or PNG')
    parser.add_argument(
        '--depth', required=True, help='aligned 16UC1 depth PNG')
    parser.add_argument(
        '--metadata', required=True, help='capture metadata JSON')
    parser.add_argument(
        '--map-file', required=True,
        help='task point JSON, e.g. myfloor3.json')
    parser.add_argument('--detector', choices=('hsv', 'onnx'), default='hsv')
    parser.add_argument('--model', help='YOLOv8-style ONNX model path')
    parser.add_argument(
        '--labels', default='', help='comma-separated ONNX class labels')
    parser.add_argument(
        '--target-label', help='object class; metadata takes precedence')
    parser.add_argument('--confidence-threshold', type=float, default=0.50)
    parser.add_argument('--hsv-lower', default='0,80,80')
    parser.add_argument('--hsv-upper', default='179,255,255')
    parser.add_argument('--min-area-px', type=float, default=600.0)
    parser.add_argument('--depth-scale', type=float, default=0.001)
    return parser.parse_args()


def main():
    args = _arguments()
    try:
        metadata = _load_json(args.metadata)
        points = _load_json(args.map_file).get('points', [])
        result = locate(
            args.color, args.depth, metadata, points, Detector(args),
            args.depth_scale)
    except (ValueError, OSError, cv2.error, json.JSONDecodeError) as error:
        print(json.dumps(
            {'status': 'error', 'error': str(error)}, ensure_ascii=False))
        return 2
    print(json.dumps(result, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
