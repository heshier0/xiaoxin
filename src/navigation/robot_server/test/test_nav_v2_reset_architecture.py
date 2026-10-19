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
    assert 'self.queue_continue_on_segment_failure = False' in server
    assert 'self.queue_stuck_backup_enabled = False' in server


def test_depth_is_shadow_by_default():
    launch = text('src/navigation/slam_control/launch/navigation.launch.py')
    site = text('src/navigation/slam_control/config/robot_site.env.sh')
    assert "_env_flag('ROBOT_USE_DEPTH_OBSTACLES', 'false')" in launch
    assert ': "${ROBOT_USE_DEPTH_OBSTACLES:=false}"' in site
    assert ': "${ROBOT_REQUIRE_DEPTH_OBSTACLES:=false}"' in site


def test_v2_bt_has_replanning_and_wait_but_no_motion_recovery():
    for name in ('nav_v2_replan_wait.xml', 'nav_v2_through_replan_wait.xml'):
        path = ROOT / 'src/navigation/slam_control/behavior_trees' / name
        ET.parse(path)
        xml = path.read_text(encoding='utf-8')
        assert 'RateController hz="1.0"' in xml
        assert 'number_of_retries="12"' in xml
        assert '<Wait ' in xml
        assert '<Spin ' not in xml
        assert '<BackUp ' not in xml
        planner_recovery = ET.parse(path).find('.//RecoveryNode[@name="PlanWithGlobalReset"]')
        assert planner_recovery.attrib['number_of_retries'] == '1'
        planner, recovery = list(planner_recovery)
        assert planner.tag == (
            'ComputePathToPose' if name == 'nav_v2_replan_wait.xml'
            else 'ComputePathThroughPoses')
        wait, clear, update_wait = list(recovery)
        assert wait.tag == 'Wait' and float(wait.attrib['wait_duration']) > 0
        assert clear.tag == 'ClearEntireCostmap'
        assert clear.attrib['service_name'] == 'global_costmap/clear_entirely_global_costmap'
        assert update_wait.tag == 'Wait' and float(update_wait.attrib['wait_duration']) > 0
        controller_recovery = ET.parse(path).find('.//Sequence[@name="ControllerLocalRecovery"]')
        assert all(
            'global_costmap' not in node.attrib.get('service_name', '')
            for node in controller_recovery.iter())


def test_nav_launch_selects_v2_bt():
    launch = text('src/navigation/slam_control/launch/navigation.launch.py')
    assert "'nav_v2_replan_wait.xml'" in launch
    assert "'nav_v2_through_replan_wait.xml'" in launch


def test_cartographer_is_mapping_only_from_v2_entry_path():
    v2 = text('src/navigation/robot_server/robot_server/http_server_v2.py')
    assert "localization_backend = 'amcl'" in v2
    assert 'Cartographer=mapping-only' in v2
    assert '/cartographer/relocalization_status' not in v2
