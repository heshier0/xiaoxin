from pathlib import Path


ROOT = Path(__file__).resolve().parents[4]
ORIGIN = ROOT / 'src/navigation/slam_control/params/nav2_params_origin.yaml'
DEPTH = ROOT / 'src/navigation/slam_control/params/nav2_params_depth_obstacles.yaml'
LAUNCH = ROOT / 'src/navigation/slam_control/launch/navigation.launch.py'
SITE = ROOT / 'src/navigation/slam_control/config/robot_site.env.sh'


def test_d435i_is_shadow_only_by_default_but_has_explicit_opt_in_profile():
    origin = ORIGIN.read_text(encoding='utf-8')
    depth = DEPTH.read_text(encoding='utf-8')
    launch = LAUNCH.read_text(encoding='utf-8')
    site = SITE.read_text(encoding='utf-8')

    local_origin = origin.split('local_costmap:', 1)[1].split('global_costmap:', 1)[0]
    global_origin = origin.split('global_costmap:', 1)[1].split('map_server:', 1)[0]
    import yaml
    params = yaml.safe_load(origin)
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]
    assert set(local["plugins"]) == {"obstacle_layer", "inflation_layer", "data_health_layer"}
    assert 'depth_obstacle_layer' not in global_origin.split('plugins:', 1)[1].split('\n', 1)[0]

    # The opt-in profile remains available for a later validated D435i rollout.
    assert 'depth_voxel_layer' in depth
    assert 'depth_obstacle_layer' in depth

    assert "_env_flag('ROBOT_USE_DEPTH_OBSTACLES', 'false')" in launch
    assert ': "${ROBOT_USE_DEPTH_OBSTACLES:=false}"' in site
    assert ': "${ROBOT_REQUIRE_DEPTH_OBSTACLES:=false}"' in site
