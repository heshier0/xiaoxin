from pathlib import Path

import yaml


REPO_ROOT = Path(__file__).resolve().parents[4]
SLAM_ROOT = REPO_ROOT / 'src/navigation/slam_control'


def test_depth_mode_loads_non_blocking_voxel_layer():
    with (SLAM_ROOT / 'params/nav2_params_depth_obstacles.yaml').open(
            'r', encoding='utf-8') as stream:
        params = yaml.safe_load(stream)

    local = params['local_costmap']['local_costmap']['ros__parameters']
    assert 'depth_voxel_layer' in local['plugins']
    assert local['depth_voxel_layer']['enabled'] is True
    assert (
        local['depth_voxel_layer']['depth_points']['expected_update_rate']
        == 0.0
    )

    global_costmap = params['global_costmap']['global_costmap']['ros__parameters']
    assert 'depth_obstacle_layer' in global_costmap['plugins']
    depth = global_costmap['depth_obstacle_layer']['depth_points']
    assert depth['topic'] == '/depth_obstacles/points'
    assert depth['data_type'] == 'PointCloud2'
    assert depth['marking'] is True
    assert depth['clearing'] is True


def test_require_depth_cannot_start_without_depth_costmap_mode():
    text = (SLAM_ROOT / 'launch/navigation.launch.py').read_text(
        encoding='utf-8')

    assert 'ROBOT_REQUIRE_DEPTH_OBSTACLES' in text
    assert 'if require_depth_obstacles and not use_depth_obstacles:' in text
    assert 'requires ROBOT_USE_DEPTH_OBSTACLES=true' in text


def test_navigation_defaults_to_required_depth_without_external_startup_env():
    text = (SLAM_ROOT / 'launch/navigation.launch.py').read_text(
        encoding='utf-8')

    assert "_env_flag('ROBOT_USE_DEPTH_OBSTACLES', 'true')" in text
    assert "'ROBOT_REQUIRE_DEPTH_OBSTACLES', 'true'" in text


def test_robot_site_enables_required_depth_mode_without_raw_pointcloud_bag():
    text = (SLAM_ROOT / 'config/robot_site.env.sh').read_text(encoding='utf-8')

    assert ': "${ROBOT_USE_DEPTH_OBSTACLES:=true}"' in text
    assert ': "${ROBOT_REQUIRE_DEPTH_OBSTACLES:=true}"' in text
    assert ': "${ROBOT_RECORD_RAW_DEPTH_POINTS:=false}"' in text
    assert 'ROBOT_USE_DEPTH_OBSTACLES' in text.split('export ', 1)[1]


def test_depth_voxel_layer_rejects_low_noise_and_clears_quickly():
    with (SLAM_ROOT / 'params/nav2_params_depth_obstacles.yaml').open(
            'r', encoding='utf-8') as stream:
        params = yaml.safe_load(stream)

    depth = params['local_costmap']['local_costmap']['ros__parameters'][
        'depth_voxel_layer']
    source = depth['depth_points']
    assert depth['z_resolution'] == 0.08
    assert depth['z_voxels'] == 12
    assert depth['mark_threshold'] == 2
    assert source['obstacle_min_range'] == 0.45
    assert source['obstacle_max_range'] == 2.2
    assert source['raytrace_max_range'] == 2.5
    assert source['min_obstacle_height'] == 0.20
    global_source = params['global_costmap']['global_costmap'][
        'ros__parameters']['depth_obstacle_layer']['depth_points']
    assert global_source['min_obstacle_height'] == 0.20
    assert global_source['observation_persistence'] == 0.15
    assert source['observation_persistence'] == 0.05


def test_lightweight_false_obstacle_check_does_not_record_raw_pointcloud():
    script = REPO_ROOT / 'tools/check_depth_false_obstacle_live.sh'
    text = script.read_text(encoding='utf-8')

    assert script.stat().st_mode & 0o111
    assert '/depth_obstacle_filter/status' in text
    assert '/local_costmap/local_costmap plugins' in text
    assert '/camera_lower/camera_lower/depth/color/points' not in text
