from pathlib import Path

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def test_upper_camera_enables_aligned_depth_and_color():
    with (PACKAGE_ROOT / 'config/camera_config.yaml').open(
            'r', encoding='utf-8') as stream:
        upper = yaml.safe_load(stream)['cameras']['upper']['realsense']

    assert upper['enable_depth'] is True
    assert upper['enable_color'] is True
    assert upper['enable_sync'] is True
    assert upper['publish_tf'] is True
    assert upper['depth_qos'] == 'SENSOR_DATA'
    assert upper['color_qos'] == 'SENSOR_DATA'
    assert upper['align_depth.enable'] is True
    assert upper['depth_module.depth_profile'] == '640x480x6'
    assert upper['rgb_camera.color_profile'] == '640x480x6'
    assert not upper.get('rotation_filter.enable', False)
    assert upper.get('rotation_filter.rotation', 0.0) == 0.0


def test_lower_camera_enables_color_and_pointcloud_for_depth_avoidance():
    with (PACKAGE_ROOT / 'config/camera_config.yaml').open(
            'r', encoding='utf-8') as stream:
        lower = yaml.safe_load(stream)['cameras']['lower']

    realsense = lower['realsense']
    assert realsense['enable_depth'] is True
    assert realsense['enable_color'] is True
    assert realsense['depth_qos'] == 'SENSOR_DATA'
    assert realsense['color_qos'] == 'SENSOR_DATA'
    assert realsense['unite_imu_method'] == 2
    assert realsense['pointcloud.enable'] is True
    assert realsense['pointcloud.ordered_pc'] is False
    assert realsense['rgb_camera.color_profile'] == '640x480x15'
    assert realsense['config_file'] == 'realsense_lower_pointcloud.yaml'


def test_lower_camera_enables_robot_neon_pointcloud_parameter_aliases():
    with (PACKAGE_ROOT / 'config/realsense_lower_pointcloud.yaml').open(
            'r', encoding='utf-8') as stream:
        params = yaml.safe_load(stream)

    assert params['pointcloud__neon_.enable'] is True
    assert params['pointcloud__neon_.ordered_pc'] is False
    assert params['pointcloud__neon_.allow_no_texture_points'] is True
    assert params['pointcloud__neon_.pointcloud_qos'] == 'SENSOR_DATA'


def test_depth_filter_publishes_pipeline_ready_status_at_heartbeat():
    text = (PACKAGE_ROOT / 'src/depth_obstacle_filter.cpp').read_text(
        encoding='utf-8')

    assert 'status_publish_hz_' in text
    assert 'publish_status' in text
    assert 'report_stats_log' in text
    assert 'pipeline_ready' in text
    assert 'clear_scene_ok' in text
    assert 'obstacle_detected' in text


def test_depth_filter_has_explicit_input_candidate_diagnostics_and_status():
    text = (PACKAGE_ROOT / 'src/depth_obstacle_filter.cpp').read_text(
        encoding='utf-8')

    assert 'declare_parameter<std::string>("input_topic", "")' in text
    assert 'DEPTH_FILTER_CANDIDATES' in text
    assert 'DEPTH_FILTER_NO_INPUT_ALL' in text
    assert 'DEPTH_FILTER_ACTIVE_INPUT' in text
    assert '"/depth_obstacle_filter/status"' in text
    assert 'std_msgs::msg::String' in text


def test_depth_filter_reports_false_obstacle_geometry_and_clusters_points():
    text = (PACKAGE_ROOT / 'src/depth_obstacle_filter.cpp').read_text(
        encoding='utf-8')

    for field in (
        'closest_x', 'closest_y', 'closest_z', 'front_corridor_points',
        'near_self_points', 'ground_band_points', 'output_points',
    ):
        assert field in text
    assert 'input_stride' in text
    assert 'max_input_points_per_frame' in text
    assert 'min_cluster_raw_points' in text
    assert 'min_cluster_voxels' in text
    assert 'source_rotation_correction_degrees' in text
    assert 'corrected_x' in text
    assert 'corrected_y' in text


def test_depth_filter_auto_selects_pointcloud_rotation_and_requires_geometry_ready():
    text = (PACKAGE_ROOT / 'src/depth_obstacle_filter.cpp').read_text(
        encoding='utf-8')

    assert 'source_rotation_auto_select' in text
    assert 'DEPTH_FILTER_ROTATION_MODE' in text
    assert 'configured_roi_candidates' in text
    assert 'identity_roi_candidates' in text
    assert 'geometry_ready' in text
    assert 'input_ready && output_ready && tf_ready && last_geometry_ready_' in text
