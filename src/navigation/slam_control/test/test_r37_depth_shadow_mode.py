from pathlib import Path

PARAMS = Path(__file__).parents[1] / 'params' / 'nav2_params_depth_obstacles.yaml'


def test_d435i_is_shadow_only_in_production_costmaps():
    text = PARAMS.read_text(encoding='utf-8')
    local_plugins = text.split('local_costmap:', 1)[1].split('global_costmap:', 1)[0]
    global_plugins = text.split('global_costmap:', 1)[1].split('map_server:', 1)[0]
    assert 'plugins: ["obstacle_layer", "inflation_layer"]' in local_plugins
    assert 'plugins: ["static_layer", "obstacle_layer", "inflation_layer"]' in global_plugins
    assert 'depth_voxel_layer:\n        plugin:' in local_plugins
    assert 'depth_voxel_layer:\n        plugin: "nav2_costmap_2d::VoxelLayer"\n        enabled: False' in local_plugins
    assert 'depth_obstacle_layer:\n        plugin: "nav2_costmap_2d::ObstacleLayer"\n        enabled: False' in global_plugins
