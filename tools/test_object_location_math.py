import math

import cv2
import numpy as np

from object_location_math import (
    nearest_tag_report,
    pixel_to_camera_point,
)
from upper_camera_region_test import locate


def test_object_location_is_relative_to_tag_heading():
    point = pixel_to_camera_point(420, 240, 2.0, 200.0, 200.0, 320.0, 240.0)
    assert point == (1.0, 0.0, 2.0)

    result = nearest_tag_report([
        {'tag': 'tag_a', 'x': 0.0, 'y': 0.0, 'theta': math.pi / 2},
        {'tag': 'tag_b', 'x': 4.0, 'y': 0.0, 'theta': 0.0},
        {'tag': 'blocked', 'x': 1.0, 'y': 0.0, 'reachable': False},
    ], 1.0, 0.0)

    assert result['tag'] == 'tag_a'
    assert result['direction_from_tag'] == 'right'
    assert result['direction_from_tag_cn'] == '右侧'
    assert round(result['distance_from_tag_m'], 3) == 1.0


def test_depth_file_and_region_produce_a_map_and_tag_result(tmp_path):
    depth = np.full((480, 640), 2000, dtype=np.uint16)
    depth_file = tmp_path / 'depth.png'
    assert cv2.imwrite(str(depth_file), depth)
    result = locate(
        depth_file,
        {
            'request_id': 'test',
            'camera_intrinsics': {
                'fx': 200, 'fy': 200, 'cx': 320, 'cy': 240},
            'map_to_camera': {'x': 1, 'y': 2, 'z': 0},
            'map_to_base': {'x': 0, 'y': 2},
        },
        [{'tag': 'tag_a', 'x': 1, 'y': 2, 'theta': 0}],
        roi=(280, 200, 80, 80))

    assert result['status'] == 'success'
    assert result['mode'] == 'manual_depth_image_region'
    assert result['nearest_tag']['tag'] == 'tag_a'
    assert result['object']['distance_from_robot_m'] == 1.0
