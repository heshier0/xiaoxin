import ast
from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


REPO_ROOT = Path(__file__).resolve().parents[4]
BT_DIR = REPO_ROOT / "src/navigation/slam_control/behavior_trees"
PARAMS_FILE = REPO_ROOT / "src/navigation/slam_control/params/nav2_params_origin.yaml"
DEPTH_PARAMS_FILE = (
    REPO_ROOT / "src/navigation/slam_control/params/nav2_params_depth_obstacles.yaml"
)
NAVIGATION_LAUNCH_FILE = (
    REPO_ROOT / "src/navigation/slam_control/launch/navigation.launch.py"
)
LOCALIZATION_LAUNCH_FILE = (
    REPO_ROOT / "src/navigation/slam_control/launch/localization.launch.py"
)
HTTP_SERVER_FILE = REPO_ROOT / "src/navigation/robot_server/robot_server/http_server.py"
OPEN_SERVER_FILE = REPO_ROOT / "src/navigation/robot_server/robot_server/open_server.py"
DEPTH_CHECK_SCRIPT = REPO_ROOT / "tools/check_depth_obstacle_pipeline.sh"
RPP_CONTROLLER_FILE = (
    REPO_ROOT
    / "src/navigation/pnc/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp"
)
CONTROLLER_SERVER_FILE = (
    REPO_ROOT / "src/navigation/pnc/nav2_controller/src/controller_server.cpp"
)
NAVIGATION_TASK_MANAGER_FILE = (
    REPO_ROOT / "src/navigation/robot_server/robot_server/navigation_task_manager.py"
)


def _controller_params():
    with PARAMS_FILE.open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    return data["controller_server"]["ros__parameters"]


def _nav2_params():
    with PARAMS_FILE.open("r", encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def _follow_path_nodes(bt_name):
    tree = ET.parse(BT_DIR / bt_name)
    return tree.findall(".//FollowPath")


def test_regular_navigation_bts_use_position_goal_checker():
    for bt_name in ("single.xml", "multiple.xml"):
        nodes = _follow_path_nodes(bt_name)
        assert nodes, f"{bt_name} has no FollowPath node"
        assert all(
            node.attrib.get("goal_checker_id") == "position_goal_checker"
            for node in nodes
        )


def test_regular_navigation_bts_smooth_paths_and_replan_slowly():
    expected_rates = {
        "single.xml": "1.5",
        "multiple.xml": "1.5",
        "nav_v2_replan_wait.xml": "1.0",
        "nav_v2_through_replan_wait.xml": "1.0",
    }
    for bt_name, expected_rate in expected_rates.items():
        tree = ET.parse(BT_DIR / bt_name)
        rate_controllers = tree.findall(".//RateController")
        smooth_nodes = tree.findall(".//SmoothPath")

        assert rate_controllers, f"{bt_name} has no RateController"
        assert all(
            node.attrib.get("hz") == expected_rate
            for node in rate_controllers
        )
        assert smooth_nodes, f"{bt_name} has no SmoothPath node"
        assert all(
            node.attrib.get("unsmoothed_path") == "{path}" and
            node.attrib.get("smoothed_path") == "{path}" and
            node.attrib.get("smoother_id") == "simple_smoother"
            for node in smooth_nodes
        )


def test_regular_navigation_controller_recovery_replans_before_spin():
    for params_file in (PARAMS_FILE, DEPTH_PARAMS_FILE):
        with params_file.open("r", encoding="utf-8") as stream:
            params = yaml.safe_load(stream)
        assert params["controller_server"]["ros__parameters"]["failure_tolerance"] == 1.5

    for bt_name in ("single.xml", "multiple.xml"):
        tree = ET.parse(BT_DIR / bt_name)
        recovery = tree.find(".//Sequence[@name='ControllerRecovery']")
        assert recovery is not None
        assert recovery.find("./BackUp") is None
        assert recovery.find("./Fallback[@name='EarlySmallSpin']") is None
        clears = recovery.findall("./ClearEntireCostmap")
        services = {node.attrib.get("service_name") for node in clears}
        assert "local_costmap/clear_entirely_local_costmap" in services
        assert "global_costmap/clear_entirely_global_costmap" not in services
        wait = recovery.find("./Wait")
        assert wait is not None
        assert wait.attrib["wait_duration"] == "0.15"
        # A spin remains available only in the later general recovery fallback.
        assert tree.find(".//RecoveryNode/Fallback/Spin") is not None or tree.find(".//Spin") is not None
        assert tree.find(".//BackUp") is None


def test_go_home_uses_early_bidirectional_spin():
    tree = ET.parse(BT_DIR / "go_home.xml")
    recovery = tree.find(".//Sequence[@name='GoHomeControllerRecovery']")

    assert recovery is not None
    assert recovery.find("./BackUp") is None
    spins = recovery.findall("./Fallback[@name='GoHomeEarlySmallSpin']/Spin")
    assert [spin.attrib["spin_dist"] for spin in spins] == ["0.20", "-0.20"]
    assert recovery.find(
        "./ClearEntireCostmap[@name='ClearLocalCostmap-GoHomeAfterEarlySpin']"
    ) is not None
    wait = recovery.find("./Wait")
    assert wait is not None
    assert wait.attrib["wait_duration"] == "0.2"


def test_packaged_navigation_bts_never_auto_backup():
    for path in BT_DIR.glob("*.xml"):
        assert ET.parse(path).find(".//BackUp") is None, path.name


def test_nav_v2_disables_business_layer_stuck_motion_recovery():
    v2_file = REPO_ROOT / "src/navigation/robot_server/robot_server/http_server_v2.py"
    text = v2_file.read_text(encoding="utf-8")

    assert "self.queue_stuck_recovery_enabled = False" in text
    assert "self.queue_nav2_failure_recovery_enabled = False" in text
    assert "self.queue_obstacle_state_machine_enabled = False" in text
    assert "self.queue_doorway_centering_enabled = False" in text


def test_velocity_smoother_preserves_the_guarded_reverse_command():
    for params_file in (PARAMS_FILE, DEPTH_PARAMS_FILE):
        with params_file.open("r", encoding="utf-8") as stream:
            params = yaml.safe_load(stream)
        smoother = params["velocity_smoother"]["ros__parameters"]
        controller = params["controller_server"]["ros__parameters"]
        follow_path = controller["FollowPath"]
        behavior = params["behavior_server"]["ros__parameters"]
        min_velocity = smoother["min_velocity"]
        assert min_velocity == [-0.08, 0.0, -0.83]
        assert smoother["max_velocity"] == [0.53, 0.0, 0.87]
        assert smoother["max_accel"] == [0.75, 0.0, 1.50]
        assert smoother["max_decel"] == [-1.17, 0.0, -1.67]
        assert follow_path["desired_linear_vel"] == 0.50
        assert follow_path["doorway_transit_max_linear_vel"] == 0.17
        assert follow_path["doorway_transit_max_angular_vel"] == 0.17
        assert controller["doorway_align_min_forward_speed"] == 0.10
        assert controller["doorway_transit_speed"] == 0.15
        assert controller["doorway_transit_max_angular_speed"] == 0.12
        assert behavior["max_rotational_vel"] == 0.50
        assert behavior["min_rotational_vel"] == 0.083
        assert behavior["rotational_acc_lim"] == 0.83


def test_single_navigation_preserves_global_dynamic_obstacles_during_controller_recovery():
    tree = ET.parse(BT_DIR / "single.xml")
    controller_recovery = tree.find(".//Sequence[@name='ControllerRecovery']")
    assert controller_recovery is not None
    services = {
        node.attrib.get("service_name")
        for node in controller_recovery.findall("./ClearEntireCostmap")
    }
    # Clear local controller state, but keep global obstacle markings so the
    # 1.5 Hz planner can route around a persistent person/obstacle. Global
    # clearing remains available only if the planner itself later fails.
    assert "local_costmap/clear_entirely_local_costmap" in services
    assert "global_costmap/clear_entirely_global_costmap" not in services
    assert tree.find(
        ".//Sequence[@name='PlannerRecovery']/ClearEntireCostmap"
        "[@service_name='global_costmap/clear_entirely_global_costmap']"
    ) is not None


def test_rpp_uses_xy_goal_checker_and_low_terminal_velocity():
    params = _controller_params()
    position_checker = params["position_goal_checker"]
    follow_path = params["FollowPath"]

    assert params["controller_plugins"] == ["FollowPath"]
    assert position_checker["xy_goal_tolerance"] == 0.14
    assert position_checker["yaw_goal_tolerance"] == 3.14
    assert follow_path["plugin"] == (
        "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
    )
    assert "primary_controller" not in follow_path
    assert follow_path["desired_linear_vel"] == 0.50
    assert follow_path["lookahead_dist"] == 0.85
    assert follow_path["min_lookahead_dist"] == 0.60
    assert follow_path["max_lookahead_dist"] == 1.20
    assert follow_path["lookahead_time"] == 3.5
    assert follow_path["min_approach_linear_velocity"] == 0.083
    assert follow_path["approach_velocity_scaling_dist"] == 0.35
    assert follow_path["regulated_linear_scaling_min_radius"] == 0.45
    assert follow_path["regulated_linear_scaling_min_speed"] == 0.133
    assert follow_path["cost_scaling_dist"] == 0.35
    assert follow_path["cost_scaling_gain"] == 1.0
    assert follow_path["use_rotate_to_heading"] is True
    assert follow_path["rotate_to_goal_heading"] is False
    assert follow_path["rotate_to_heading_min_angle"] == 0.60
    assert follow_path["rotate_to_heading_exit_angle"] == 0.22
    assert follow_path["rotate_to_heading_angular_vel"] == 0.33
    assert follow_path["max_angular_accel"] == 2.50


def test_go_home_reuses_the_single_rpp_controller():
    params = _controller_params()
    go_home_follow_path = _follow_path_nodes("go_home.xml")[0]

    assert go_home_follow_path.attrib["controller_id"] == "FollowPath"
    assert go_home_follow_path.attrib["goal_checker_id"] == "position_goal_checker"
    assert "GoHomeFollowPath" not in params


def test_default_local_costmap_does_not_require_depth_points():
    params = _nav2_params()
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]
    global_params = params["global_costmap"]["global_costmap"]["ros__parameters"]

    assert local["plugins"] == ["obstacle_layer", "inflation_layer", "data_health_layer"]
    assert local["depth_voxel_layer"]["enabled"] is False
    assert "depth_voxel_layer" not in global_params["plugins"]


def test_opt_in_depth_costmap_is_non_blocking():
    with DEPTH_PARAMS_FILE.open("r", encoding="utf-8") as stream:
        params = yaml.safe_load(stream)
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]

    assert local["plugins"] == [
        "obstacle_layer",
        "depth_voxel_layer",
        "inflation_layer",
        "data_health_layer",
    ]
    depth = local["depth_voxel_layer"]
    assert depth["plugin"] == "nav2_costmap_2d::VoxelLayer"
    assert depth["observation_sources"] == "depth_points"
    assert depth["depth_points"]["topic"] == "/depth_obstacles/points"
    assert depth["depth_points"]["data_type"] == "PointCloud2"
    assert depth["depth_points"]["marking"] is True
    assert depth["depth_points"]["clearing"] is True
    assert depth["depth_points"]["expected_update_rate"] == 0.0

    global_costmap = params["global_costmap"]["global_costmap"]["ros__parameters"]
    assert global_costmap["plugins"] == [
        "static_layer",
        "obstacle_layer",
        "depth_obstacle_layer",
        "inflation_layer",
        "data_health_layer",
    ]
    global_depth = global_costmap["depth_obstacle_layer"]
    assert global_depth["plugin"] == "nav2_costmap_2d::ObstacleLayer"
    assert global_depth["depth_points"]["topic"] == "/depth_obstacles/points"
    assert global_depth["depth_points"]["observation_persistence"] == 0.50


def test_navigation_launch_uses_depth_params_only_when_explicitly_enabled():
    text = NAVIGATION_LAUNCH_FILE.read_text(encoding="utf-8")

    assert "_env_flag('ROBOT_USE_DEPTH_OBSTACLES', 'false')" in text
    assert "nav2_params_origin.yaml" in text
    assert "nav2_params_depth_obstacles.yaml" in text


def test_navigation_cpu_affinities_reserve_three_cores_for_nav2():
    text = NAVIGATION_LAUNCH_FILE.read_text(encoding="utf-8")

    expected_defaults = {
        "nav2_cpu_affinity": "0,2,7",
        "collision_monitor_cpu_affinity": "3",
        "rotation_safety_cpu_affinity": "5",
        "auto_docking_cpu_affinity": "5",
    }
    for name, default in expected_defaults.items():
        assert f"'{name}',\n        default_value='{default}'" in text
        assert f"prefix=['taskset -c ', {name}]" in text

    assert len({0, 2, 7}) >= 3
    assert {0, 2, 7}.isdisjoint({1, 3, 4, 5, 6})


def test_cartographer_defaults_to_two_cpu_cores():
    text = LOCALIZATION_LAUNCH_FILE.read_text(encoding="utf-8")

    assert "LaunchConfiguration('cpu_affinity', default='4,6')" in text
    assert "'cpu_affinity',\n            default_value='4,6'" in text
    assert "high-performance CPU 4 plus lightly loaded CPU 6" in text
    assert "prefix=['taskset -c ', cpu_affinity]" in text


def test_depth_pipeline_health_check_covers_topic_tf_and_costmap():
    text = DEPTH_CHECK_SCRIPT.read_text(encoding="utf-8")

    assert DEPTH_CHECK_SCRIPT.stat().st_mode & 0o111
    assert "ros2 topic list -t" in text
    assert "ros2 topic hz /depth_obstacles/points" in text
    assert "tf2_echo base_link camera_lower_depth_optical_frame" in text
    assert "ros2 param get /local_costmap/local_costmap plugins" in text


def test_default_navigation_bag_records_amcl_and_control_diagnostics():
    tree = ast.parse(HTTP_SERVER_FILE.with_name('bag_recorder.py').read_text(encoding="utf-8"))
    topics = None
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(
            isinstance(target, ast.Name) and target.id == "NAVIGATION_TOPICS"
            for target in node.targets
        ):
            topics = ast.literal_eval(node.value)
            break

    assert topics is not None
    for required in (
        "/tf", "/tf_static", "/odom", "/wheel_odom", "/imu/data_raw",
        "/scan", "/plan", "/map", "/amcl_pose",
        "/depth_obstacle_filter/status",
    ):
        assert required in topics
    for high_bandwidth in (
        "/particle_cloud", "/depth_obstacles/points",
        "/local_costmap/costmap_raw", "/global_costmap/costmap_raw",
    ):
        assert high_bandwidth not in topics
    for legacy in (
        "/cartographer/relocalization_status",
        "/cartographer_pose",
        "/cartographer/local_slam_pose",
        "/cartographer/map_to_published_pose",
        "/localization_drift_diagnostics",
        "/localization_drift_event",
    ):
        assert legacy not in topics


def test_task_bag_is_opt_in_and_tail_is_five_minutes():
    text = HTTP_SERVER_FILE.with_name('bag_recorder.py').read_text(encoding='utf-8')
    tree = ast.parse(text)
    config = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'RecorderConfig')
    fields = {n.target.id: ast.literal_eval(n.value) for n in config.body
              if isinstance(n, ast.AnnAssign)}
    assert fields['enabled'] is True
    assert fields['tail_seconds'] == 300
    assert "os.environ.get('ROBOT_NAV_BAG_ENABLED', 'false')" in text


def test_ros_executor_starts_after_server_state_initialization():
    text = HTTP_SERVER_FILE.read_text(encoding="utf-8")

    assert text.index("self.spin_thread.start()") > text.index("self._wheel_odom_lock")
    assert text.index("self.spin_thread.start()") > text.index("self._setup_routes()")


def test_rpp_collision_warning_is_throttled():
    text = RPP_CONTROLLER_FILE.read_text(encoding="utf-8")

    assert (
        'RCLCPP_WARN_THROTTLE(\n'
        '        logger_, *clock_, 1000,\n'
        '        "RegulatedPurePursuitController detected collision ahead!'
    ) in text


def test_controller_server_does_not_override_nav2_for_ordinary_obstacles():
    text = CONTROLLER_SERVER_FILE.read_text(encoding="utf-8")
    branch = text.split("if (generic_realtime_avoidance_only_) {", 1)[1]
    branch = branch.split("scene_mode_ = SCENE_OPEN;", 1)[0]

    assert "publishZeroVelocity()" not in branch


def test_generic_avoidance_skips_unused_scan_scene_classification():
    text = CONTROLLER_SERVER_FILE.read_text(encoding="utf-8")

    generic_branch = text.index("if (generic_realtime_avoidance_only_) {")
    scan_processing = text.index(
        "std::lock_guard<std::mutex> lock(scan_mutex_);",
        generic_branch,
    )
    assert generic_branch < scan_processing


def test_rpp_can_disable_terminal_goal_rotation_independently():
    text = RPP_CONTROLLER_FILE.read_text(encoding="utf-8")

    assert ".rotate_to_goal_heading" in text
    assert "rotate_to_goal_heading_" in text
    assert "rotate_to_goal_heading_ &&" in text


def test_task_yaw_alignment_defaults_to_safe_cmd_vel_chain():
    text = HTTP_SERVER_FILE.read_text(encoding="utf-8")

    assert 'DIRECT_CMD_TOPIC = os.environ.get("ROBOT_DIRECT_CMD_TOPIC", "/cmd_vel_alignment")' in text
    assert 'DIRECT_CMD_TOPIC = "/cmd_vel_alignment"' in text
    assert 'SINGLE_FINAL_ACCEPT_DISTANCE = float(os.environ.get("ROBOT_SINGLE_FINAL_ACCEPT_DISTANCE", "0.14"))' in text
    assert 'SINGLE_FINAL_YAW_ALIGN_DISTANCE = float(os.environ.get("ROBOT_SINGLE_FINAL_YAW_ALIGN_DISTANCE", "0.14"))' in text


def test_velocity_commands_have_one_writer_into_smoother():
    text = NAVIGATION_LAUNCH_FILE.read_text(encoding="utf-8")

    assert "[('cmd_vel', '/cmd_vel_controller')]" in text
    assert "[('cmd_vel', '/cmd_vel_recovery')]" in text
    assert "'output_topic': '/cmd_vel_nav'" in text
    assert "('cmd_vel', '/cmd_vel_nav')," in text


def test_localization_launch_starts_r3_drift_monitor():
    text = LOCALIZATION_LAUNCH_FILE.read_text(encoding="utf-8")
    assert "executable='localization_drift_monitor'" in text
    assert "'launch_drift_monitor', default='true'" in text


def test_r3_drift_monitor_compares_raw_local_slam_odom_wheel_and_imu():
    monitor_file = REPO_ROOT / "src/navigation/slam_control/slam_control/localization_drift_monitor.py"
    text = monitor_file.read_text(encoding="utf-8")
    assert "LOCAL_SLAM_VS_ODOM_DIVERGENCE" in text
    assert "WHEEL_EKF_PATH_MISMATCH" in text
    assert "IMU_ODOM_YAW_MISMATCH" in text
    assert "ODOM_SCALE_CANDIDATE" in text
    assert "/cartographer/local_slam_pose" in text
    assert "/cartographer_pose" in text
    assert "/cartographer/map_to_published_pose" in text


def test_task_manager_owns_final_stable_hold_constant():
    text = NAVIGATION_TASK_MANAGER_FILE.read_text(encoding="utf-8")
    assert 'ROBOT_SINGLE_FINAL_STABLE_HOLD_SEC' in text
    assert 'SINGLE_FINAL_STABLE_HOLD_SEC = float(' in text


def test_r32_drift_monitor_is_route_agnostic_and_emits_context_snapshots():
    monitor_file = REPO_ROOT / "src/navigation/slam_control/slam_control/localization_drift_monitor.py"
    text = monitor_file.read_text(encoding="utf-8")
    assert "_hotspots" not in text
    assert "DRIFT_SNAPSHOT" in text
    assert "ODOM_SCALE_PERSISTENT_CANDIDATE" in text
    assert "/localization_drift_event" in text


def test_r32_encoder_scale_is_configurable_not_auto_guessed():
    common_file = REPO_ROOT / "src/hardware/robot_control_node/src/robot_unit/common.hpp"
    node_file = REPO_ROOT / "src/hardware/robot_control_node/src/robot_node.cpp"
    foot_file = REPO_ROOT / "src/hardware/robot_control_node/src/robot_unit/robot_foot.cpp"
    common = common_file.read_text(encoding="utf-8")
    node = node_file.read_text(encoding="utf-8")
    foot = foot_file.read_text(encoding="utf-8")
    assert "encoder_counts_per_motor_rev = 65536.0" in common
    assert 'declare_parameter<double>("encoder_counts_per_motor_rev", 65536.0)' in node
    assert "cfg_.encoder_counts_per_motor_rev" in foot
    assert "196608" not in common + node + foot


def test_planner_and_precise_checker_share_upper_arrival_budget():
    tree = ast.parse(HTTP_SERVER_FILE.read_text(encoding='utf-8'))
    assignment = next(n for n in tree.body if isinstance(n, ast.Assign) and
                      any(isinstance(t, ast.Name) and t.id == 'SINGLE_FINAL_ACCEPT_DISTANCE'
                          for t in n.targets))
    accept = float(assignment.value.args[0].args[1].value)
    for path in (PARAMS_FILE, DEPTH_PARAMS_FILE):
        params = yaml.safe_load(path.read_text(encoding='utf-8'))
        control = params['controller_server']['ros__parameters']
        planner = params['planner_server']['ros__parameters']['GridBased']
        resolution = params['global_costmap']['global_costmap']['ros__parameters']['resolution']
        precise = control['precise_goal_checker']
        assert control['position_goal_checker']['xy_goal_tolerance'] == accept
        assert precise['plugin'] == 'nav2_controller::PositionGoalChecker'
        assert 'yaw_goal_tolerance' not in precise
        # 栅格中心偏移、规划容差和控制误差不能合计超过上层验收预算。
        assert planner['tolerance'] + precise['xy_goal_tolerance'] + resolution * 2**0.5 / 2 < accept
