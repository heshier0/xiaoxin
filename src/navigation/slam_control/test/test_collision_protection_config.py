import ast
import math
from pathlib import Path

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]


def test_collision_lifecycle_failure_does_not_deactivate_navigation():
    tree = ast.parse((ROOT / 'launch/navigation.launch.py').read_text())
    nodes = next(n for n in ast.walk(tree) if isinstance(n, ast.Assign) and
                 any(isinstance(t, ast.Name) and t.id == 'lifecycle_nodes' for t in n.targets))
    names = ast.literal_eval(nodes.value)
    assert 'planner_server' in names and 'controller_server' in names
    assert 'collision_monitor' not in names and 'waypoint_follower' not in names
    safety = next(n for n in ast.walk(tree) if isinstance(n, ast.Call) and
                  any(k.arg == 'name' and isinstance(k.value, ast.Constant) and
                      k.value.value == 'lifecycle_manager_safety' for k in n.keywords))
    params = next(k.value for k in safety.keywords if k.arg == 'parameters').elts[0]
    isolated = next(v for k, v in zip(params.keys, params.values) if k.value == 'node_names')
    assert ast.literal_eval(isolated) == ['collision_monitor']


@pytest.mark.parametrize('profile', ['origin', 'depth_obstacles'])
def test_navigation_profiles_share_translation_and_sensor_freshness_policy(profile):
    params = yaml.safe_load((ROOT / f'params/nav2_params_{profile}.yaml').read_text())
    progress = params['controller_server']['ros__parameters']['progress_checker']
    assert progress['required_movement_radius'] == 0.08
    assert progress['movement_time_allowance'] == 40.0
    assert 'required_movement_angle' not in progress
    local = params['local_costmap']['local_costmap']['ros__parameters']
    global_map = params['global_costmap']['global_costmap']['ros__parameters']
    assert local['transform_tolerance'] == global_map['transform_tolerance'] == 1.0
    assert local['obstacle_layer']['scan']['observation_persistence'] == global_map['obstacle_layer']['scan']['observation_persistence']
    if profile == 'depth_obstacles':
        assert local['depth_voxel_layer']['depth_points']['observation_persistence'] == global_map['depth_obstacle_layer']['depth_points']['observation_persistence']


@pytest.mark.parametrize('profile', ['origin', 'depth_obstacles'])
def test_inverted_scan_retains_both_sides_at_height_boundary(profile):
    tree = ast.parse((ROOT / 'launch/laser.launch.py').read_text())
    call = next(node for node in ast.walk(tree) if isinstance(node, ast.Call)
                and any(k.arg == 'name' and isinstance(k.value, ast.Constant)
                        and k.value.value == 'base_to_laser' for k in node.keywords))
    args = ast.literal_eval(next(k.value for k in call.keywords if k.arg == 'arguments'))
    values = dict(zip(args[::2], args[1::2]))
    qx, qy, qz, qw = (float(values[key]) for key in ('--qx', '--qy', '--qz', '--qw'))
    # 倒装必须保留左右翻转；前方 X 不反向，扫描平面不能倾斜。
    assert (qx, qy, qz, qw) == (1.0, 0.0, 0.0, 0.0)
    params = yaml.safe_load((ROOT / f'params/nav2_params_{profile}.yaml').read_text())
    for map_name in ('local_costmap', 'global_costmap'):
        layer = params[map_name][map_name]['ros__parameters']['obstacle_layer']
        minimum = layer['scan']['min_obstacle_height']
        for laser_y in (-0.20, 0.20):
            y = (1 - 2 * qx * qx) * laser_y
            z = 2 * (qy * qz + qx * qw) * laser_y
            assert y * laser_y < 0
            assert z >= minimum
            # 旧现场近似翻转角产生的负高度也必须通过数值容差。
            assert math.sin(3.14159) * laser_y >= minimum


@pytest.mark.parametrize('profile', ['origin', 'depth_obstacles'])
def test_bed_corner_echoes_enter_full_width_stop_zone(profile):
    params = yaml.safe_load((ROOT / f'params/nav2_params_{profile}.yaml').read_text())
    local = params['local_costmap']['local_costmap']['ros__parameters']
    footprint = ast.literal_eval(local['footprint'])
    width = max(abs(y) for x, y in footprint) + local['footprint_padding']
    monitor = params['collision_monitor']['ros__parameters']
    stop = monitor['StopFront']
    xs, ys = stop['points'][::2], stop['points'][1::2]
    assert stop['action_type'] == 'stop'
    assert max(ys) >= width and min(ys) <= -width
    assert min(xs) <= max(x for x, y in footprint) + local['footprint_padding']
    # 事故回波在 y≈0.148 m，旧中央停车带无法覆盖；两侧都要保护。
    for y in (0.148, -0.148):
        assert min(xs) <= 0.415 <= max(xs) and min(ys) <= y <= max(ys)


@pytest.mark.parametrize('profile', ['origin', 'depth_obstacles'])
def test_final_safety_chain_is_the_only_realtime_collision_authority(profile):
    params = yaml.safe_load((ROOT / f'params/nav2_params_{profile}.yaml').read_text())
    controller = params['controller_server']['ros__parameters']['FollowPath']
    monitor = params['collision_monitor']['ros__parameters']

    assert controller['use_collision_detection'] is False
    assert controller['use_cost_regulated_linear_velocity_scaling'] is True
    assert monitor['StopFront']['enabled'] is True
    assert monitor['StopFront']['action_type'] == 'stop'
    assert monitor['scan']['enabled'] is True


def test_depth_profile_feeds_final_collision_monitor():
    params = yaml.safe_load((ROOT / 'params/nav2_params_depth_obstacles.yaml').read_text())
    monitor = params['collision_monitor']['ros__parameters']
    assert 'depth_points' in monitor['observation_sources']
    assert monitor['depth_points']['type'] == 'pointcloud'
    assert monitor['depth_points']['topic'] == '/depth_obstacles/points'
    assert monitor['depth_points']['max_height'] >= 1.2
    assert params['rotation_safety_filter']['ros__parameters']['use_depth_obstacles'] is True


def test_rotation_filter_uses_selected_parameter_file_including_explicit_override():
    tree = ast.parse((ROOT / 'launch/navigation.launch.py').read_text())
    call = next(node for node in ast.walk(tree) if isinstance(node, ast.Call)
                and any(k.arg == 'name' and isinstance(k.value, ast.Constant)
                        and k.value.value == 'rotation_safety_filter' for k in node.keywords))
    parameters = next(k.value for k in call.keywords if k.arg == 'parameters')
    assert isinstance(parameters.elts[0], ast.Name)
    assert parameters.elts[0].id == 'configured_params'
