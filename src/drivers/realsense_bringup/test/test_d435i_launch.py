import importlib.util
from pathlib import Path

import pytest
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
FILTER_SOURCE = PACKAGE_ROOT / 'src' / 'depth_obstacle_filter.cpp'


def _load_launch_module():
    launch_path = PACKAGE_ROOT / 'launch' / 'd435i.launch.py'
    spec = importlib.util.spec_from_file_location('d435i_launch', launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_parse_rs_enumerate_maps_usb_ports_to_serial_numbers():
    module = _load_launch_module()
    output = """
Device info:
    Name                          :     Intel RealSense D435I
    Serial Number                 :     243722071350
    Physical Port                 :     /sys/devices/pci0000:00/0000:00:14.0/usb8/8-1/8-1.2/8-1.2:1.0/video4linux/video0
    USB Port ID                   :     8-1.2

Device info:
    Name                          :     Intel RealSense D435I
    Serial Number                 :     243722073472
    Physical Port                 :     /sys/devices/pci0000:00/0000:00:14.0/usb8/8-1/8-1.4/8-1.4:1.0/video4linux/video2
    USB Port ID                   :     8-1.4
"""

    assert module._parse_rs_enumerate_devices(output) == {
        '8-1.2': '243722071350',
        '8-1.4': '243722073472',
    }


def test_normalize_realsense_physical_id_to_usb_port_id():
    module = _load_launch_module()

    assert module._normalize_usb_port_id('8-1.2-3') == '8-1.2'
    assert module._normalize_usb_port_id('8-1.4') == '8-1.4'


def test_resolve_camera_serials_reports_missing_configured_port():
    module = _load_launch_module()
    cameras = {
        'upper': {'usb_port_id': '8-1.2'},
        'lower': {'usb_port_id': '8-1.4'},
    }

    with pytest.raises(RuntimeError, match='upper.*8-1.2.*connected.*8-1.4'):
        module._resolve_camera_serials(cameras, {'8-1.4': '243722073472'})


def test_resolve_camera_serials_allows_missing_configured_port():
    module = _load_launch_module()
    cameras = {
        'upper': {'usb_port_id': '8-1.2'},
        'lower': {'usb_port_id': '8-1.4'},
    }

    assert module._resolve_camera_serials(
        cameras,
        {'8-1.4': '243722073472'},
        allow_missing=True,
    ) == {'lower': '243722073472'}


def test_lower_camera_enables_depth_and_color_pointcloud():
    config_path = PACKAGE_ROOT / 'config' / 'camera_config.yaml'
    with config_path.open('r', encoding='utf-8') as stream:
        lower = yaml.safe_load(stream)['cameras']['lower']

    realsense = lower['realsense']
    assert realsense['depth_module.depth_profile'] == '424x240x15'
    assert realsense['rgb_camera.color_profile'] == '640x480x15'
    assert realsense['enable_color'] is True
    assert realsense['enable_infra1'] is False
    assert realsense['enable_infra2'] is False
    assert realsense['pointcloud.enable'] is True
    assert realsense['pointcloud.allow_no_texture_points'] is True


def test_lower_camera_depth_filter_uses_base_link_roi_and_voxel_grid():
    module = _load_launch_module()
    config_path = PACKAGE_ROOT / 'config' / 'camera_config.yaml'
    with config_path.open('r', encoding='utf-8') as stream:
        lower = yaml.safe_load(stream)['cameras']['lower']

    params = module._depth_obstacle_filter_parameters(lower)

    assert params == {
        'input_topic_candidates': [
            '/camera_lower/camera_lower/depth/color/points',
            '/camera_lower/camera_lower/depth/points',
            '/camera_lower/camera_lower/points',
        ],
        'output_topic': '/depth_obstacles/points',
        'target_frame': 'base_link',
        'min_x': 0.5,
        'max_x': 2.2,
        'min_y': -1.0,
        'max_y': 1.0,
        'min_z': 0.15,
        'max_z': 1.2,
        'voxel_size': 0.05,
        'max_rate_hz': 8.0,
        'input_stride': 4,
        'max_input_points_per_frame': 25000,
        'debug_log_period_sec': 5.0,
        'status_publish_hz': 1.0,
        'self_mask_max_x': 0.5,
        'self_mask_half_width': 0.38,
        'self_mask_max_z': 0.4,
        'cluster_leaf': 0.12,
        'min_cluster_raw_points': 30,
        'min_cluster_voxels': 3,
        'transform_timeout': 0.1,
        'source_rotation_correction_degrees': -180.0,
    }


def test_depth_filter_does_not_correct_pointcloud_when_image_rotation_is_disabled():
    module = _load_launch_module()
    camera = {
        'realsense': {
            'rotation_filter.enable': False,
            'rotation_filter.rotation': 180.0,
        },
        'depth_obstacle_filter': {'enabled': True},
    }

    assert module._depth_obstacle_filter_parameters(camera) == {
        'source_rotation_correction_degrees': -0.0,
    }


def test_depth_filter_reports_input_output_and_failure_health():
    text = FILTER_SOURCE.read_text(encoding='utf-8')

    assert 'input_topic_candidates' in text
    assert 'DEPTH_FILTER_STATS' in text
    assert 'DEPTH_FILTER_NO_INPUT' in text
    assert 'DEPTH_FILTER_TF_FAIL' in text
    assert 'tf_fail_count_' in text
    assert 'invalid_cloud_count_' in text
