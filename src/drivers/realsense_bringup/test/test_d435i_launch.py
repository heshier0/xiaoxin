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


def test_launch_starts_lower_by_usb_port_when_startup_scan_fails(monkeypatch):
    module = _load_launch_module()
    lower = {
        'usb_port_id': '8-1.4',
        'camera_name': 'camera_lower',
        'camera_namespace': 'camera_lower',
        'tf': {
            'xyz': [0.0, 0.0, 0.1],
            'rpy': [0.0, 0.0, 0.0],
            'parent': 'base_link',
            'child': 'camera_lower_link',
        },
        'realsense': {},
        'depth_obstacle_filter': {'enabled': True},
    }
    camera_calls = []

    def fail_scan():
        raise RuntimeError('camera hardware is still starting')

    def fake_camera(camera, usb_port_override=None, serial_no=None):
        camera_calls.append((camera['usb_port_id'], serial_no))
        return 'camera'

    monkeypatch.setattr(module, '_load_usb_ports_config', lambda: {'lower': lower})
    monkeypatch.setattr(module, '_scan_realsense_devices', fail_scan)
    monkeypatch.setattr(module, '_realsense_node', fake_camera)
    monkeypatch.setattr(module, '_depth_obstacle_filter', lambda camera: 'filter')
    monkeypatch.setattr(module, '_static_tf', lambda camera: 'tf')
    monkeypatch.setattr(module, 'LogInfo', lambda msg: ('log', msg))

    class FakeContext:
        launch_configurations = {
            'camera': 'lower',
            'usb_port_id': '',
            'camera_start_delay': '2.0',
        }

        def perform_substitution(self, substitution):
            return substitution.perform(self)

    context = FakeContext()
    actions = module._launch_setup(context)

    assert camera_calls == [('8-1.4', None)]
    assert actions[-3:] == ['camera', 'filter', 'tf']


def test_realsense_node_waits_indefinitely_and_reconnects():
    module = _load_launch_module()
    parameters = module._realsense_node_parameters({
        'usb_port_id': '8-1.4',
        'camera_name': 'camera_lower',
        'camera_namespace': 'camera_lower',
        'realsense': {},
    })

    assert parameters['wait_for_device_timeout'] == -1.0
    assert parameters['reconnect_timeout'] == 6.0


def test_realsense_node_uses_serial_without_usb_port():
    module = _load_launch_module()
    parameters = module._realsense_node_parameters({
        'usb_port_id': '6-1',
        'camera_name': 'camera_lower',
        'camera_namespace': 'camera_lower',
        'realsense': {},
    }, serial_no='254522076043')

    assert parameters['serial_no'] == '_254522076043'
    assert parameters['usb_port_id'] == ''


def test_realsense_node_uses_usb_port_without_serial():
    module = _load_launch_module()
    parameters = module._realsense_node_parameters({
        'usb_port_id': '6-1',
        'camera_name': 'camera_lower',
        'camera_namespace': 'camera_lower',
        'realsense': {},
    })

    assert parameters['serial_no'] == ''
    assert parameters['usb_port_id'] == '6-1'


def test_realsense_node_uses_concrete_isolated_parameters(monkeypatch):
    module = _load_launch_module()
    captured = {}

    def capture_node(**kwargs):
        captured.update(kwargs)
        return 'camera-node'

    monkeypatch.setattr(module, 'Node', capture_node)

    action = module._realsense_node({
        'usb_port_id': '8-1.4',
        'camera_name': 'camera_lower',
        'camera_namespace': 'camera_lower',
        'realsense': {'enable_depth': True},
    })

    assert action == 'camera-node'
    assert captured['package'] == 'realsense2_camera'
    assert captured['executable'] == 'realsense2_camera_node'
    assert captured['namespace'] == 'camera_lower'
    assert captured['name'] == 'camera_lower'
    assert captured['parameters'][0]['serial_no'] == ''
    assert captured['parameters'][0]['usb_port_id'] == '8-1.4'


def test_realsense_node_loads_flat_config_file(monkeypatch):
    module = _load_launch_module()
    monkeypatch.setattr(
        module,
        'get_package_share_directory',
        lambda package: str(PACKAGE_ROOT),
    )
    parameter_sets = module._realsense_node_parameter_sets({
        'usb_port_id': '8-1.4',
        'camera_name': 'camera_lower',
        'camera_namespace': 'camera_lower',
        'realsense': {'config_file': 'realsense_lower_pointcloud.yaml'},
    })

    assert len(parameter_sets) == 2
    assert parameter_sets[1]['pointcloud__neon_.enable'] is True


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
        'min_z': 0.20,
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
        'source_rotation_auto_select': True,
        'source_rotation_auto_min_roi_points': 20,
        'source_rotation_correction_degrees': -180.0,
        'auto_recovery.enabled': True,
        'auto_recovery.reset_service': '/camera_lower/camera_lower/hw_reset',
        'auto_recovery.stale_input_sec': 3.0,
        'auto_recovery.startup_grace_sec': 15.0,
        'auto_recovery.cooldown_sec': 30.0,
        'auto_recovery.response_timeout_sec': 5.0,
        'auto_recovery.max_attempts': 2,
        'auto_recovery.attempt_window_sec': 300.0,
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
    assert 'DEPTH_AUTO_RECOVERY_HW_RESET' in text
    assert 'auto_recovery.reset_service' in text
