import ast
import math
from pathlib import Path

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]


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
def test_bed_corner_echoes_enter_wide_slowdown_zone(profile):
    params = yaml.safe_load((ROOT / f'params/nav2_params_{profile}.yaml').read_text())
    local = params['local_costmap']['local_costmap']['ros__parameters']
    footprint = ast.literal_eval(local['footprint'])
    width = max(abs(y) for x, y in footprint) + local['footprint_padding']
    monitor = params['collision_monitor']['ros__parameters']
    slowdown = monitor['StopNearWide']
    xs, ys = slowdown['points'][::2], slowdown['points'][1::2]
    assert slowdown['action_type'] == 'slowdown'
    assert max(ys) >= min(width, 0.25) and min(ys) <= -min(width, 0.25)
    assert min(xs) <= max(x for x, y in footprint)
    # 事故回波在 y≈0.148 m，两侧都必须进入近场减速区。
    for y in (0.148, -0.148):
        assert min(xs) <= 0.415 <= max(xs) and min(ys) <= y <= max(ys)


@pytest.mark.parametrize('profile', ['origin', 'depth_obstacles'])
def test_emergency_stop_is_limited_to_front_center(profile):
    params = yaml.safe_load((ROOT / f'params/nav2_params_{profile}.yaml').read_text())
    monitor = params['collision_monitor']['ros__parameters']
    stop = monitor['StopFrontCenter']
    xs, ys = stop['points'][::2], stop['points'][1::2]
    assert stop['action_type'] == 'stop'
    assert min(xs) == 0.28 and max(xs) == 0.42
    assert min(ys) == -0.10 and max(ys) == 0.10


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
