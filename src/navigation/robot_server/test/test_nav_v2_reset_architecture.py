from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[4]


def text(path):
    return (ROOT / path).read_text(encoding='utf-8')


def test_navigation_localization_is_amcl_not_cartographer():
    launch = text('src/navigation/slam_control/launch/amcl_localization.launch.py')
    assert "package='nav2_amcl'" in launch
    assert "executable='amcl'" in launch
    assert "package='nav2_map_server'" in launch
    assert 'cartographer_node' not in launch


def test_process_manager_uses_amcl_for_localization_and_cartographer_for_mapping():
    manager = text('src/navigation/robot_server/robot_server/slam_process_manager.py')
    assert "'amcl_localization.launch.py'" in manager
    assert "'imu_mapping.launch.py'" in manager
    loc_block = manager.split('Localization_Command = [', 1)[1].split(']', 1)[0]
    assert 'cartographer' not in loc_block.lower()


def test_open_server_uses_v2_compatibility_shell():
    server = text('src/navigation/robot_server/robot_server/open_server.py')
    assert 'NavigationServerV2' in server
    assert 'default_map_prefix' in server


def test_amcl_initial_pose_has_covariance():
    navigator = text('src/navigation/robot_server/robot_server/robot_navigator.py')
    assert 'setInitialPoseByPointWithCovariance' in navigator
    assert 'msg.pose.covariance[0] = xy_var' in navigator
    assert 'msg.pose.covariance[35] = yaw_var' in navigator
    assert "'amcl_pose'" in navigator


def test_queue_business_layer_recoveries_disabled_in_v2():
    server = text('src/navigation/robot_server/robot_server/http_server_v2.py')
    assert 'self.queue_obstacle_state_machine_enabled = False' in server
    assert 'self.queue_stuck_recovery_enabled = False' in server
    assert 'self.queue_nav2_failure_recovery_enabled = False' in server
    assert 'self.queue_doorway_centering_enabled = False' in server
    assert 'self.queue_segment_anchor_enabled = False' in server
    assert 'self.queue_continue_on_segment_failure = False' not in server
    assert 'self.queue_stuck_backup_enabled = False' in server


def test_depth_is_shadow_by_default():
    launch = text('src/navigation/slam_control/launch/navigation.launch.py')
    site = text('src/navigation/slam_control/config/robot_site.env.sh')
    assert "_env_flag('ROBOT_USE_DEPTH_OBSTACLES', 'false')" in launch
    assert ': "${ROBOT_USE_DEPTH_OBSTACLES:=false}"' in site
    assert ': "${ROBOT_REQUIRE_DEPTH_OBSTACLES:=false}"' in site


def test_single_navigation_bt_does_not_duplicate_task_manager_recovery():
    path = ROOT / 'src/navigation/slam_control/behavior_trees/nav_v2_replan_wait.xml'
    tree = ET.parse(path)
    assert tree.find('.//RateController').attrib['hz'] == '1.0'
    assert tree.find('.//FollowPath').attrib['goal_checker_id'] == 'position_goal_checker'
    for tag in ('RecoveryNode', 'ClearEntireCostmap', 'Spin', 'BackUp', 'Wait'):
        assert tree.find('.//' + tag) is None


def test_direct_through_poses_bt_uses_shared_task_recovery():
    path = ROOT / 'src/navigation/slam_control/behavior_trees/nav_v2_through_replan_wait.xml'
    tree = ET.parse(path)
    assert tree.find('.//ComputePathThroughPoses') is not None
    assert tree.find(".//KeepLastPath") is not None
    assert tree.find(".//RecoveryNode") is None
    assert tree.find(".//ClearEntireCostmap") is None
    assert tree.find(".//Wait") is None
    assert tree.find('.//Spin') is None
    assert tree.find('.//BackUp') is None


def test_nav_launch_selects_v2_bt():
    launch = text('src/navigation/slam_control/launch/navigation.launch.py')
    assert "'nav_v2_replan_wait.xml'" in launch
    assert "'nav_v2_through_replan_wait.xml'" in launch


def test_cartographer_is_mapping_only_from_v2_entry_path():
    v2 = text('src/navigation/robot_server/robot_server/http_server_v2.py')
    assert "localization_backend = 'amcl'" in v2
    assert 'Cartographer=mapping-only' in v2
    assert '/cartographer/relocalization_status' not in v2


def test_unreliable_ultrasonic_is_not_a_motion_control_input():
    paths = (
        'src/navigation/slam_control/slam_control/rotation_safety_filter.py',
        'src/navigation/pnc/nav2_controller/src/controller_server.cpp',
        'src/navigation/pnc/nav2_controller/include/nav2_controller/controller_server.hpp',
        'src/navigation/pnc/nav2_behaviors/plugins/back_up.cpp',
        'src/navigation/pnc/nav2_behaviors/include/nav2_behaviors/plugins/back_up.hpp',
    )
    for path in paths:
        source = text(path).lower()
        assert 'ultrasonic' not in source, path
        assert 'int16multiarray' not in source, path
