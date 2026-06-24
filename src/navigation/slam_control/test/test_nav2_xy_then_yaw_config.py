from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


REPO_ROOT = Path(__file__).resolve().parents[4]
BT_DIR = REPO_ROOT / "src/navigation/slam_control/behavior_trees"
PARAMS_FILE = REPO_ROOT / "src/navigation/slam_control/params/nav2_params_origin.yaml"
HTTP_SERVER_FILE = REPO_ROOT / "src/navigation/robot_server/robot_server/http_server.py"
RPP_CONTROLLER_FILE = (
    REPO_ROOT
    / "src/navigation/pnc/nav2_regulated_pure_pursuit_controller/src/regulated_pure_pursuit_controller.cpp"
)


def _controller_params():
    with PARAMS_FILE.open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    return data["controller_server"]["ros__parameters"]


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
    for bt_name in ("single.xml", "multiple.xml"):
        tree = ET.parse(BT_DIR / bt_name)
        rate_controllers = tree.findall(".//RateController")
        smooth_nodes = tree.findall(".//SmoothPath")

        assert rate_controllers, f"{bt_name} has no RateController"
        assert all(node.attrib.get("hz") == "1.0" for node in rate_controllers)
        assert smooth_nodes, f"{bt_name} has no SmoothPath node"
        assert all(
            node.attrib.get("unsmoothed_path") == "{path}" and
            node.attrib.get("smoothed_path") == "{path}" and
            node.attrib.get("smoother_id") == "simple_smoother"
            for node in smooth_nodes
        )


def test_rpp_uses_xy_goal_checker_and_low_terminal_velocity():
    params = _controller_params()
    position_checker = params["position_goal_checker"]
    follow_path = params["FollowPath"]

    assert params["controller_plugins"] == ["FollowPath", "GoHomeFollowPath"]
    assert position_checker["xy_goal_tolerance"] == 0.14
    assert position_checker["yaw_goal_tolerance"] == 3.14
    assert follow_path["plugin"] == (
        "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
    )
    assert "primary_controller" not in follow_path
    assert follow_path["desired_linear_vel"] == 0.20
    assert follow_path["lookahead_dist"] == 0.85
    assert follow_path["min_lookahead_dist"] == 0.60
    assert follow_path["max_lookahead_dist"] == 1.20
    assert follow_path["lookahead_time"] == 3.5
    assert follow_path["min_approach_linear_velocity"] == 0.05
    assert follow_path["approach_velocity_scaling_dist"] == 0.35
    assert follow_path["regulated_linear_scaling_min_radius"] == 0.45
    assert follow_path["regulated_linear_scaling_min_speed"] == 0.08
    assert follow_path["cost_scaling_dist"] == 0.35
    assert follow_path["cost_scaling_gain"] == 1.0
    assert follow_path["use_rotate_to_heading"] is True
    assert follow_path["rotate_to_goal_heading"] is False
    assert follow_path["rotate_to_heading_min_angle"] == 0.35
    assert follow_path["rotate_to_heading_angular_vel"] == 0.20
    assert follow_path["max_angular_accel"] == 0.50


def test_go_home_uses_task_managed_heading_before_rpp():
    params = _controller_params()
    regular = params["FollowPath"]
    go_home = params["GoHomeFollowPath"]
    go_home_follow_path = _follow_path_nodes("go_home.xml")[0]

    assert go_home_follow_path.attrib["controller_id"] == "GoHomeFollowPath"
    assert go_home_follow_path.attrib["goal_checker_id"] == "position_goal_checker"
    assert go_home["plugin"] == regular["plugin"]
    assert go_home["desired_linear_vel"] == regular["desired_linear_vel"]
    assert go_home["use_collision_detection"] is True
    assert go_home["use_rotate_to_heading"] is False
    assert regular["use_rotate_to_heading"] is True


def test_rpp_can_disable_terminal_goal_rotation_independently():
    text = RPP_CONTROLLER_FILE.read_text(encoding="utf-8")

    assert ".rotate_to_goal_heading" in text
    assert "rotate_to_goal_heading_" in text
    assert "rotate_to_goal_heading_ &&" in text


def test_task_yaw_alignment_defaults_to_safe_cmd_vel_chain():
    text = HTTP_SERVER_FILE.read_text(encoding="utf-8")

    assert 'DIRECT_CMD_TOPIC = os.environ.get("ROBOT_DIRECT_CMD_TOPIC", "/cmd_vel_nav")' in text
    assert 'SINGLE_FINAL_ACCEPT_DISTANCE = float(os.environ.get("ROBOT_SINGLE_FINAL_ACCEPT_DISTANCE", "0.14"))' in text
    assert 'SINGLE_FINAL_YAW_ALIGN_DISTANCE = float(os.environ.get("ROBOT_SINGLE_FINAL_YAW_ALIGN_DISTANCE", "0.14"))' in text
