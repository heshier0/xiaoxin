// Copyright (c) 2019 Intel Corporation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <chrono>
#include <vector>
#include <memory>
#include <string>
#include <utility>
#include <limits>
#include <cmath>
#include <algorithm>
#include <sstream>

#include "lifecycle_msgs/msg/state.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav_2d_utils/conversions.hpp"
#include "nav_2d_utils/tf_help.hpp"
#include "nav2_util/node_utils.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_controller/controller_server.hpp"

using namespace std::chrono_literals;
using rcl_interfaces::msg::ParameterType;
using std::placeholders::_1;

namespace nav2_controller
{

namespace
{

double normalizeAngle(double angle)
{
  while (angle > M_PI) {
    angle -= 2.0 * M_PI;
  }
  while (angle < -M_PI) {
    angle += 2.0 * M_PI;
  }
  return angle;
}

enum SceneModeId
{
  SCENE_OPEN = 0,
  SCENE_WALL_LEFT = 1,
  SCENE_WALL_RIGHT = 2,
  SCENE_DOOR_ALIGN = 3,
  SCENE_DOOR_TRAVERSE = 4,
  SCENE_CORRIDOR = 5,
  SCENE_WALL_BREAKAWAY = 6
};

}  // namespace

ControllerServer::ControllerServer(const rclcpp::NodeOptions & options)
: nav2_util::LifecycleNode("controller_server", "", options),
  progress_checker_loader_("nav2_core", "nav2_core::ProgressChecker"),
  default_progress_checker_id_{"progress_checker"},
  default_progress_checker_type_{"nav2_controller::SimpleProgressChecker"},
  goal_checker_loader_("nav2_core", "nav2_core::GoalChecker"),
  default_goal_checker_ids_{"goal_checker"},
  default_goal_checker_types_{"nav2_controller::SimpleGoalChecker"},
  lp_loader_("nav2_core", "nav2_core::Controller"),
  default_ids_{"FollowPath"},
  default_types_{"dwb_core::DWBLocalPlanner"}
{
  RCLCPP_INFO(get_logger(), "Creating controller server");

  declare_parameter("controller_frequency", 20.0);

  declare_parameter("progress_checker_plugin", default_progress_checker_id_);
  declare_parameter("goal_checker_plugins", default_goal_checker_ids_);
  declare_parameter("controller_plugins", default_ids_);
  declare_parameter("min_x_velocity_threshold", rclcpp::ParameterValue(0.0001));
  declare_parameter("min_y_velocity_threshold", rclcpp::ParameterValue(0.0001));
  declare_parameter("min_theta_velocity_threshold", rclcpp::ParameterValue(0.0001));

  declare_parameter("speed_limit_topic", rclcpp::ParameterValue("speed_limit"));

  declare_parameter("failure_tolerance", rclcpp::ParameterValue(0.0));
  declare_parameter("publish_zero_velocity", rclcpp::ParameterValue(true));
  declare_parameter("staged_goal_mode", rclcpp::ParameterValue(staged_goal_mode_));
  declare_parameter("staged_goal_distance", rclcpp::ParameterValue(staged_goal_distance_));
  declare_parameter(
    "staged_goal_min_path_length",
    rclcpp::ParameterValue(staged_goal_min_path_length_));
  declare_parameter(
    "staged_phase1_xy_tolerance",
    rclcpp::ParameterValue(staged_phase1_xy_tolerance_));
  declare_parameter(
    "staged_phase1_yaw_tolerance",
    rclcpp::ParameterValue(staged_phase1_yaw_tolerance_));
  declare_parameter(
    "staged_phase2_xy_tolerance",
    rclcpp::ParameterValue(staged_phase2_xy_tolerance_));
  declare_parameter(
    "staged_phase2_yaw_tolerance",
    rclcpp::ParameterValue(staged_phase2_yaw_tolerance_));
//#######
  declare_parameter(
    "final_goal_position_only_tolerance",
    rclcpp::ParameterValue(final_goal_position_only_tolerance_));
  declare_parameter(
    "final_goal_strict_position_only_tolerance",
    rclcpp::ParameterValue(final_goal_strict_position_only_tolerance_));
  declare_parameter(
    "final_goal_yaw_tolerance",
    rclcpp::ParameterValue(final_goal_yaw_tolerance_));
  declare_parameter(
    "final_goal_latch_time",
    rclcpp::ParameterValue(final_goal_latch_time_));
  declare_parameter(
    "final_goal_max_speed",
    rclcpp::ParameterValue(final_goal_max_speed_));
  declare_parameter(
    "final_goal_max_angular_speed",
    rclcpp::ParameterValue(final_goal_max_angular_speed_));
  declare_parameter(
    "final_goal_yaw_managed_by_post_spin",
    rclcpp::ParameterValue(final_goal_yaw_managed_by_post_spin_));
  declare_parameter(
    "front_stop_base_distance",
    rclcpp::ParameterValue(front_stop_base_distance_));
  declare_parameter(
    "front_stop_speed_gain",
    rclcpp::ParameterValue(front_stop_speed_gain_));
  declare_parameter(
    "front_emergency_stop_enabled",
    rclcpp::ParameterValue(front_emergency_stop_enabled_));
  declare_parameter(
    "front_emergency_stop_distance",
    rclcpp::ParameterValue(front_emergency_stop_distance_));
  declare_parameter(
    "front_emergency_stop_lateral_margin",
    rclcpp::ParameterValue(front_emergency_stop_lateral_margin_));
  declare_parameter(
    "doorway_side_frame_y_margin",
    rclcpp::ParameterValue(doorway_side_frame_y_margin_));
  declare_parameter(
    "laser_offset_x",
    rclcpp::ParameterValue(laser_offset_x_));
  declare_parameter(
    "laser_offset_y",
    rclcpp::ParameterValue(laser_offset_y_));
  declare_parameter(
    "laser_yaw",
    rclcpp::ParameterValue(laser_yaw_));
  declare_parameter(
    "laser_flip_y",
    rclcpp::ParameterValue(laser_flip_y_));
  declare_parameter(
    "doorway_align_min_forward_speed",
    rclcpp::ParameterValue(doorway_align_min_forward_speed_));
  declare_parameter(
    "doorway_align_min_forward_clearance",
    rclcpp::ParameterValue(doorway_align_min_forward_clearance_));
  declare_parameter(
    "doorway_exit_commit_hold_sec",
    rclcpp::ParameterValue(doorway_exit_commit_hold_sec_));
  declare_parameter(
    "doorway_transit_min_opening",
    rclcpp::ParameterValue(doorway_transit_min_opening_));
  declare_parameter(
    "doorway_transit_min_front_clearance",
    rclcpp::ParameterValue(doorway_transit_min_front_clearance_));
  declare_parameter(
    "doorway_transit_speed",
    rclcpp::ParameterValue(doorway_transit_speed_));
  declare_parameter(
    "doorway_transit_max_angular_speed",
    rclcpp::ParameterValue(doorway_transit_max_angular_speed_));
  declare_parameter(
    "doorway_transit_hold_sec",
    rclcpp::ParameterValue(doorway_transit_hold_sec_));
  declare_parameter(
    "generic_realtime_avoidance_only",
    rclcpp::ParameterValue(generic_realtime_avoidance_only_));
//############
  // The costmap node is used in the implementation of the controller
  costmap_ros_ = std::make_shared<nav2_costmap_2d::Costmap2DROS>(
    "local_costmap", std::string{get_namespace()}, "local_costmap");
}

ControllerServer::~ControllerServer()
{
  progress_checker_.reset();
  goal_checkers_.clear();
  controllers_.clear();
  costmap_thread_.reset();
}

nav2_util::CallbackReturn
ControllerServer::on_configure(const rclcpp_lifecycle::State & /*state*/)
{
  auto node = shared_from_this();

  RCLCPP_INFO(get_logger(), "Configuring controller interface");

  get_parameter("progress_checker_plugin", progress_checker_id_);
  if (progress_checker_id_ == default_progress_checker_id_) {
    nav2_util::declare_parameter_if_not_declared(
      node, default_progress_checker_id_ + ".plugin",
      rclcpp::ParameterValue(default_progress_checker_type_));
  }

  RCLCPP_INFO(get_logger(), "getting goal checker plugins..");
  get_parameter("goal_checker_plugins", goal_checker_ids_);
  if (goal_checker_ids_ == default_goal_checker_ids_) {
    for (size_t i = 0; i < default_goal_checker_ids_.size(); ++i) {
      nav2_util::declare_parameter_if_not_declared(
        node, default_goal_checker_ids_[i] + ".plugin",
        rclcpp::ParameterValue(default_goal_checker_types_[i]));
    }
  }

  get_parameter("controller_plugins", controller_ids_);
  if (controller_ids_ == default_ids_) {
    for (size_t i = 0; i < default_ids_.size(); ++i) {
      nav2_util::declare_parameter_if_not_declared(
        node, default_ids_[i] + ".plugin",
        rclcpp::ParameterValue(default_types_[i]));
    }
  }

  controller_types_.resize(controller_ids_.size());
  goal_checker_types_.resize(goal_checker_ids_.size());

  get_parameter("controller_frequency", controller_frequency_);
  get_parameter("min_x_velocity_threshold", min_x_velocity_threshold_);
  get_parameter("min_y_velocity_threshold", min_y_velocity_threshold_);
  get_parameter("min_theta_velocity_threshold", min_theta_velocity_threshold_);
  RCLCPP_INFO(get_logger(), "Controller frequency set to %.4fHz", controller_frequency_);

  std::string speed_limit_topic;
  get_parameter("speed_limit_topic", speed_limit_topic);
  get_parameter("failure_tolerance", failure_tolerance_);
  get_parameter("publish_zero_velocity", publish_zero_velocity_);
  get_parameter("staged_goal_mode", staged_goal_mode_);
  get_parameter("staged_goal_distance", staged_goal_distance_);
  get_parameter("staged_goal_min_path_length", staged_goal_min_path_length_);
  get_parameter("staged_phase1_xy_tolerance", staged_phase1_xy_tolerance_);
  get_parameter("staged_phase1_yaw_tolerance", staged_phase1_yaw_tolerance_);
  get_parameter("staged_phase2_xy_tolerance", staged_phase2_xy_tolerance_);
  get_parameter("staged_phase2_yaw_tolerance", staged_phase2_yaw_tolerance_);

  get_parameter("final_goal_position_only_tolerance", final_goal_position_only_tolerance_);
  get_parameter(
    "final_goal_strict_position_only_tolerance",
    final_goal_strict_position_only_tolerance_);
  get_parameter("final_goal_yaw_tolerance", final_goal_yaw_tolerance_);
  get_parameter("final_goal_latch_time", final_goal_latch_time_);
  get_parameter("final_goal_max_speed", final_goal_max_speed_);
  get_parameter("final_goal_max_angular_speed", final_goal_max_angular_speed_);
  get_parameter("final_goal_yaw_managed_by_post_spin", final_goal_yaw_managed_by_post_spin_);
  get_parameter("front_stop_base_distance", front_stop_base_distance_);
  get_parameter("front_stop_speed_gain", front_stop_speed_gain_);
  get_parameter("front_emergency_stop_enabled", front_emergency_stop_enabled_);
  get_parameter("front_emergency_stop_distance", front_emergency_stop_distance_);
  get_parameter("front_emergency_stop_lateral_margin", front_emergency_stop_lateral_margin_);
  get_parameter("doorway_side_frame_y_margin", doorway_side_frame_y_margin_);
  get_parameter("laser_offset_x", laser_offset_x_);
  get_parameter("laser_offset_y", laser_offset_y_);
  get_parameter("laser_yaw", laser_yaw_);
  get_parameter("laser_flip_y", laser_flip_y_);
  get_parameter("doorway_align_min_forward_speed", doorway_align_min_forward_speed_);
  get_parameter("doorway_align_min_forward_clearance", doorway_align_min_forward_clearance_);
  get_parameter("doorway_exit_commit_hold_sec", doorway_exit_commit_hold_sec_);
  get_parameter("doorway_transit_min_opening", doorway_transit_min_opening_);
  get_parameter("doorway_transit_min_front_clearance", doorway_transit_min_front_clearance_);
  get_parameter("doorway_transit_speed", doorway_transit_speed_);
  get_parameter("doorway_transit_max_angular_speed", doorway_transit_max_angular_speed_);
  get_parameter("doorway_transit_hold_sec", doorway_transit_hold_sec_);
  get_parameter("generic_realtime_avoidance_only", generic_realtime_avoidance_only_);

  doorway_escape_until_ = now();
  doorway_escape_cooldown_until_ = now();
  doorway_centerline_until_ = now();
  doorway_transit_until_ = now();
  scene_mode_until_ = now();
  scene_progress_deadline_ = now();
  scene_mode_ = SCENE_OPEN;
  scene_progress_pose_valid_ = false;

  costmap_ros_->configure();
  // Launch a thread to run the costmap node
  costmap_thread_ = std::make_unique<nav2_util::NodeThread>(costmap_ros_);

  try {
    progress_checker_type_ = nav2_util::get_plugin_type_param(node, progress_checker_id_);
    progress_checker_ = progress_checker_loader_.createUniqueInstance(progress_checker_type_);
    RCLCPP_INFO(
      get_logger(), "Created progress_checker : %s of type %s",
      progress_checker_id_.c_str(), progress_checker_type_.c_str());
    progress_checker_->initialize(node, progress_checker_id_);
  } catch (const pluginlib::PluginlibException & ex) {
    RCLCPP_FATAL(
      get_logger(),
      "Failed to create progress_checker. Exception: %s", ex.what());
    return nav2_util::CallbackReturn::FAILURE;
  }

  for (size_t i = 0; i != goal_checker_ids_.size(); i++) {
    try {
      goal_checker_types_[i] = nav2_util::get_plugin_type_param(node, goal_checker_ids_[i]);
      nav2_core::GoalChecker::Ptr goal_checker =
        goal_checker_loader_.createUniqueInstance(goal_checker_types_[i]);
      RCLCPP_INFO(
        get_logger(), "Created goal checker : %s of type %s",
        goal_checker_ids_[i].c_str(), goal_checker_types_[i].c_str());
      goal_checker->initialize(node, goal_checker_ids_[i], costmap_ros_);
      goal_checkers_.insert({goal_checker_ids_[i], goal_checker});
    } catch (const pluginlib::PluginlibException & ex) {
      RCLCPP_FATAL(
        get_logger(),
        "Failed to create goal checker. Exception: %s", ex.what());
      return nav2_util::CallbackReturn::FAILURE;
    }
  }

  for (size_t i = 0; i != goal_checker_ids_.size(); i++) {
    goal_checker_ids_concat_ += goal_checker_ids_[i] + std::string(" ");
  }

  RCLCPP_INFO(
    get_logger(),
    "Controller Server has %s goal checkers available.", goal_checker_ids_concat_.c_str());

  for (size_t i = 0; i != controller_ids_.size(); i++) {
    try {
      controller_types_[i] = nav2_util::get_plugin_type_param(node, controller_ids_[i]);
      nav2_core::Controller::Ptr controller =
        lp_loader_.createUniqueInstance(controller_types_[i]);
      RCLCPP_INFO(
        get_logger(), "Created controller : %s of type %s",
        controller_ids_[i].c_str(), controller_types_[i].c_str());
      controller->configure(
        node, controller_ids_[i],
        costmap_ros_->getTfBuffer(), costmap_ros_);
      controllers_.insert({controller_ids_[i], controller});
    } catch (const pluginlib::PluginlibException & ex) {
      RCLCPP_FATAL(
        get_logger(),
        "Failed to create controller. Exception: %s", ex.what());
      return nav2_util::CallbackReturn::FAILURE;
    }
  }

  for (size_t i = 0; i != controller_ids_.size(); i++) {
    controller_ids_concat_ += controller_ids_[i] + std::string(" ");
  }

  RCLCPP_INFO(
    get_logger(),
    "Controller Server has %s controllers available.", controller_ids_concat_.c_str());

  odom_sub_ = std::make_unique<nav_2d_utils::OdomSubscriber>(node);
  vel_publisher_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);
  data_health_publisher_ = create_publisher<std_msgs::msg::String>("~/navigation_data_health", 1);
  // 从控制器自己的 TF 缓冲和地图检查消费链，不能借用其它节点的健康状态。
  data_health_timer_ = create_wall_timer(500ms, [this]() {
    if (!data_health_publisher_->is_activated()) {return;}
    geometry_msgs::msg::PoseStamped pose;
    const bool pose_ok = costmap_ros_->getRobotPose(pose);
    const double pose_age = pose_ok ? (now() - rclcpp::Time(pose.header.stamp)).seconds() : 9999.0;
    const bool tf_ok = pose_ok && pose_age >= -0.05 && pose_age <= 0.5 &&
      costmap_ros_->getTfBuffer()->canTransform(
      "map", pose.header.frame_id, tf2_ros::fromMsg(pose.header.stamp));
    std::ostringstream body;
    body.precision(16);
    body << "{\"stamp\":" << now().seconds()
         << ",\"costmap_current\":" << (costmap_ros_->isCurrent() ? "true" : "false")
         << ",\"pose_age_sec\":" << pose_age
         << ",\"tf_ready\":" << (tf_ok ? "true" : "false") << "}";
    std_msgs::msg::String message;
    message.data = body.str();
    data_health_publisher_->publish(message);
  });
  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan",
      rclcpp::SystemDefaultsQoS(),
      std::bind(&ControllerServer::scanCallback, this, std::placeholders::_1));
  ultrasonic_sub_ = create_subscription<std_msgs::msg::Int16MultiArray>(
      "/ultrasonic_ranges",
      rclcpp::SystemDefaultsQoS(),
      std::bind(&ControllerServer::ultrasonicCallback, this, std::placeholders::_1));

  // Create the action server that we implement with our followPath method
  action_server_ = std::make_unique<ActionServer>(
    shared_from_this(),
    "follow_path",
    std::bind(&ControllerServer::computeControl, this),
    nullptr,
    std::chrono::milliseconds(500),
    true);

  // Set subscribtion to the speed limiting topic
  speed_limit_sub_ = create_subscription<nav2_msgs::msg::SpeedLimit>(
    speed_limit_topic, rclcpp::QoS(10),
    std::bind(&ControllerServer::speedLimitCallback, this, std::placeholders::_1));

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
ControllerServer::on_activate(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Activating");

  costmap_ros_->activate();
  ControllerMap::iterator it;
  for (it = controllers_.begin(); it != controllers_.end(); ++it) {
    it->second->activate();
  }
  vel_publisher_->on_activate();
  data_health_publisher_->on_activate();
  action_server_->activate();

  auto node = shared_from_this();
  // Add callback for dynamic parameters
  dyn_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(&ControllerServer::dynamicParametersCallback, this, _1));

  // create bond connection
  createBond();

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
ControllerServer::on_deactivate(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Deactivating");

  action_server_->deactivate();
  ControllerMap::iterator it;
  for (it = controllers_.begin(); it != controllers_.end(); ++it) {
    it->second->deactivate();
  }

  /*
   * The costmap is also a lifecycle node, so it may have already fired on_deactivate
   * via rcl preshutdown cb. Despite the rclcpp docs saying on_shutdown callbacks fire
   * in the order added, the preshutdown callbacks clearly don't per se, due to using an
   * unordered_set iteration. Once this issue is resolved, we can maybe make a stronger
   * ordering assumption: https://github.com/ros2/rclcpp/issues/2096
   */
  costmap_ros_->deactivate();

  publishZeroVelocity();
  vel_publisher_->on_deactivate();
  data_health_publisher_->on_deactivate();
  dyn_params_handler_.reset();

  // destroy bond connection
  destroyBond();

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
ControllerServer::on_cleanup(const rclcpp_lifecycle::State & /*state*/)
{
  RCLCPP_INFO(get_logger(), "Cleaning up");

  // Cleanup the helper classes
  ControllerMap::iterator it;
  for (it = controllers_.begin(); it != controllers_.end(); ++it) {
    it->second->cleanup();
  }
  controllers_.clear();

  goal_checkers_.clear();

  costmap_ros_->cleanup();


  // Release any allocated resources
  action_server_.reset();
  odom_sub_.reset();
  scan_sub_.reset();
  costmap_thread_.reset();
  vel_publisher_.reset();
  data_health_timer_.reset();
  data_health_publisher_.reset();
  speed_limit_sub_.reset();
  ultrasonic_sub_.reset();

  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn
ControllerServer::on_shutdown(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Shutting down");
  return nav2_util::CallbackReturn::SUCCESS;
}

bool ControllerServer::findControllerId(
  const std::string & c_name,
  std::string & current_controller)
{
  if (controllers_.find(c_name) == controllers_.end()) {
    if (controllers_.size() == 1 && c_name.empty()) {
      RCLCPP_WARN_ONCE(
        get_logger(), "No controller was specified in action call."
        " Server will use only plugin loaded %s. "
        "This warning will appear once.", controller_ids_concat_.c_str());
      current_controller = controllers_.begin()->first;
    } else {
      RCLCPP_ERROR(
        get_logger(), "FollowPath called with controller name %s, "
        "which does not exist. Available controllers are: %s.",
        c_name.c_str(), controller_ids_concat_.c_str());
      return false;
    }
  } else {
    RCLCPP_DEBUG(get_logger(), "Selected controller: %s.", c_name.c_str());
    current_controller = c_name;
  }

  return true;
}

void ControllerServer::scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
{
  std::lock_guard<std::mutex> lock(scan_mutex_);
  latest_scan_ = scan;
}

void ControllerServer::ultrasonicCallback(const std_msgs::msg::Int16MultiArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(ultrasonic_mutex_);
  latest_ultrasonic_ = msg;
}

bool ControllerServer::findGoalCheckerId(
  const std::string & c_name,
  std::string & current_goal_checker)
{
  if (goal_checkers_.find(c_name) == goal_checkers_.end()) {
    if (goal_checkers_.size() == 1 && c_name.empty()) {
      RCLCPP_WARN_ONCE(
        get_logger(), "No goal checker was specified in parameter 'current_goal_checker'."
        " Server will use only plugin loaded %s. "
        "This warning will appear once.", goal_checker_ids_concat_.c_str());
      current_goal_checker = goal_checkers_.begin()->first;
    } else {
      RCLCPP_ERROR(
        get_logger(), "FollowPath called with goal_checker name %s in parameter"
        " 'current_goal_checker', which does not exist. Available goal checkers are: %s.",
        c_name.c_str(), goal_checker_ids_concat_.c_str());
      return false;
    }
  } else {
    RCLCPP_DEBUG(get_logger(), "Selected goal checker: %s.", c_name.c_str());
    current_goal_checker = c_name;
  }

  return true;
}
// 主循环
void ControllerServer::computeControl()
{
  RCLCPP_INFO(get_logger(), "Received a goal, begin computing control effort.");

  try {
    std::string c_name = action_server_->get_current_goal()->controller_id;
    std::string current_controller;
    if (findControllerId(c_name, current_controller)) {
      current_controller_ = current_controller;
    } else {
      action_server_->terminate_current();
      return;
    }

    std::string gc_name = action_server_->get_current_goal()->goal_checker_id;
    std::string current_goal_checker;
    if (findGoalCheckerId(gc_name, current_goal_checker)) {
      current_goal_checker_ = current_goal_checker;
    } else {
      action_server_->terminate_current();
      return;
    }

    following_path_goal_locked_ = false;
    setPlannerPath(action_server_->get_current_goal()->path);
    progress_checker_->reset();

    last_valid_cmd_time_ = now();
    waiting_for_navigation_data_ = false;
    rclcpp::WallRate loop_rate(controller_frequency_);
    while (rclcpp::ok()) {
      if (action_server_ == nullptr || !action_server_->is_server_active()) {
        RCLCPP_DEBUG(get_logger(), "Action server unavailable or inactive. Stopping.");
        return;
      }

      if (action_server_->is_cancel_requested()) {
        RCLCPP_INFO(get_logger(), "Goal was canceled. Stopping the robot.");
        action_server_->terminate_all();
        publishZeroVelocity();
        return;
      }

      // 数据等待期间零速且响应取消，不把停等时间算作有效运动或碰撞失败。
      rclcpp::WallRate r(10);
      while (!costmap_ros_->isCurrent()) {
        publishZeroVelocity();
        if (!rclcpp::ok() || !action_server_->is_server_active() ||
          action_server_->is_cancel_requested())
        {
          action_server_->terminate_all();
          return;
        }
        waiting_for_navigation_data_ = true;
        last_valid_cmd_time_ = now();
        progress_checker_->reset();
        r.sleep();
      }

      updateGlobalPath(); // 调用插件的setPlan函数

      if (isGoalReached()) {
        RCLCPP_INFO(get_logger(), "Reached the goal before computing next command!");
        break;
      }

      computeAndPublishVelocity();  // 调用插件的computeVelocityCommands函数

      if (isGoalReached()) {
        RCLCPP_INFO(get_logger(), "Reached the goal!");
        break; // 如果没到位，就一直在循环里
      }

      if (!loop_rate.sleep()) {
        RCLCPP_WARN(
          get_logger(), "Control loop missed its desired rate of %.4fHz",
          controller_frequency_);
      }
    }
  } catch (nav2_core::PlannerException & e) {
    if (isGoalReached()) {
      RCLCPP_WARN(
        this->get_logger(),
        "Controller exception ignored because final convergence fallback accepted: %s",
        e.what());
    } else {
      RCLCPP_ERROR(this->get_logger(), "%s", e.what());
      publishZeroVelocity();
      action_server_->terminate_current();
      return;
    }
  } catch (std::exception & e) {
    RCLCPP_ERROR(this->get_logger(), "%s", e.what());
    publishZeroVelocity();
    std::shared_ptr<Action::Result> result = std::make_shared<Action::Result>();
    action_server_->terminate_current(result);
    return;
  }

  RCLCPP_DEBUG(get_logger(), "Controller succeeded, setting result");

  if (publish_zero_velocity_) {
    publishZeroVelocity();
  }

  // TODO(orduno) #861 Handle a pending preemption and set controller name
  action_server_->succeeded_current();
}

void ControllerServer::setPlannerPath(const nav_msgs::msg::Path & path)
{
  RCLCPP_DEBUG(
    get_logger(),
    "Providing path to the controller %s", current_controller_.c_str());
  if (path.poses.empty()) {
    throw nav2_core::PlannerException("Invalid path, Path is empty.");
  }
  if (following_path_goal_locked_) {
    controllers_[current_controller_]->setPlan(path);
    current_path_ = path;
    RCLCPP_DEBUG(
      get_logger(),
      "Replanned path update only; keeping locked final goal (%.2f, %.2f)",
      final_goal_pose_.pose.position.x, final_goal_pose_.pose.position.y);
    return;
  }

  controllers_[current_controller_]->setPlan(path);

  final_goal_pose_ = path.poses.back();
  final_goal_pose_.header.frame_id = path.header.frame_id;
  end_pose_ = final_goal_pose_;
  in_final_goal_phase_ = true;

  //
  final_goal_xy_latch_ = false;
  final_goal_latch_start_ = now();
  //

  if (staged_goal_mode_ && current_goal_checker_ != "precise_goal_checker") {
    geometry_msgs::msg::PoseStamped staging_pose;
    if (computeStagingGoalPose(path, staging_pose)) {
      end_pose_ = staging_pose;
      in_final_goal_phase_ = false;
      setCurrentGoalCheckerTolerances(staged_phase1_xy_tolerance_, staged_phase1_yaw_tolerance_);
      RCLCPP_INFO(
        get_logger(),
        "Staged goal enabled. Stage-1 target (%.2f, %.2f), final target (%.2f, %.2f).",
        end_pose_.pose.position.x, end_pose_.pose.position.y,
        final_goal_pose_.pose.position.x, final_goal_pose_.pose.position.y);
    } else {
      setCurrentGoalCheckerTolerances(staged_phase2_xy_tolerance_, staged_phase2_yaw_tolerance_);
      RCLCPP_INFO(get_logger(), "Staged goal skipped for short path, tracking final goal directly.");
    }
  }

  goal_checkers_[current_goal_checker_]->reset();

  RCLCPP_INFO(
    get_logger(), "Path end point is (%.2f, %.2f)",
    end_pose_.pose.position.x, end_pose_.pose.position.y);

  scene_mode_ = SCENE_OPEN;
  scene_progress_pose_valid_ = false;
  doorway_centerline_mode_active_ = false;
  doorway_centerline_heading_ = 0.0;
  doorway_transit_active_ = false;
  doorway_transit_heading_ = 0.0;
  setDoorwayTransitCollisionAllowance(false);
  doorway_escape_phase_ = 0;
  doorway_escape_direction_ = 0;

  current_path_ = path;
  following_path_goal_locked_ = true;
}

bool ControllerServer::computeStagingGoalPose(
  const nav_msgs::msg::Path & path,
  geometry_msgs::msg::PoseStamped & staging_pose)
{
  const auto & poses = path.poses;
  if (poses.size() < 2) {
    return false;
  }

  const double total_path_length = nav2_util::geometry_utils::calculate_path_length(path);
  if (total_path_length < staged_goal_min_path_length_ ||
    total_path_length <= staged_goal_distance_ + 0.05)
  {
    return false;
  }

  double retreat_distance = staged_goal_distance_;
  for (size_t i = poses.size() - 1; i > 0; --i) {
    const auto & curr = poses[i];
    const auto & prev = poses[i - 1];
    const double segment_length = nav2_util::geometry_utils::euclidean_distance(curr, prev);
    if (segment_length < 1e-6) {
      continue;
    }

    if (retreat_distance <= segment_length) {
      const double ratio_from_curr = retreat_distance / segment_length;
      staging_pose.header = path.header;
      staging_pose.pose.position.x =
        curr.pose.position.x + (prev.pose.position.x - curr.pose.position.x) * ratio_from_curr;
      staging_pose.pose.position.y =
        curr.pose.position.y + (prev.pose.position.y - curr.pose.position.y) * ratio_from_curr;
      staging_pose.pose.position.z =
        curr.pose.position.z + (prev.pose.position.z - curr.pose.position.z) * ratio_from_curr;
      staging_pose.pose.orientation = curr.pose.orientation;
      return true;
    }

    retreat_distance -= segment_length;
  }

  return false;
}

void ControllerServer::setCurrentGoalCheckerTolerances(double xy_tolerance, double yaw_tolerance)
{
  // 精确补位保留自身容差，不能被普通导航的阶段容差覆盖。
  if (current_goal_checker_ == "precise_goal_checker") {
    return;
  }
  if (goal_checkers_.find(current_goal_checker_) == goal_checkers_.end()) {
    return;
  }

  const auto result = set_parameters_atomically(
    {
      rclcpp::Parameter(current_goal_checker_ + ".xy_goal_tolerance", xy_tolerance),
      rclcpp::Parameter(current_goal_checker_ + ".yaw_goal_tolerance", yaw_tolerance)
    });

  if (!result.successful) {
    //RCLCPP_WARN(
    RCLCPP_DEBUG(
      get_logger(),
      //"Failed to update goal checker tolerance to (xy=%.3f, yaw=%.3f): %s",
      "Goal checker update goal checker tolerance to (xy=%.3f, yaw=%.3f): %s",
      xy_tolerance, yaw_tolerance, result.reason.c_str());
  }
}

void ControllerServer::setDoorwayTransitCollisionAllowance(bool active)
{
  if (doorway_collision_allowance_active_ == active || current_controller_.empty()) {
    return;
  }

  const auto result = set_parameters_atomically(
    {rclcpp::Parameter(current_controller_ + ".doorway_transit_active", active)});
  if (!result.successful) {
    RCLCPP_WARN(
      get_logger(), "Failed to update doorway transit collision allowance to %d: %s",
      active ? 1 : 0, result.reason.c_str());
    return;
  }

  doorway_collision_allowance_active_ = active;
  RCLCPP_INFO(
    get_logger(), "Doorway transit collision allowance %s",
    active ? "enabled" : "disabled");
}

void ControllerServer::computeAndPublishVelocity()
{
  geometry_msgs::msg::PoseStamped pose;

  if (!getRobotPose(pose)) {
    waiting_for_navigation_data_ = true;
    last_valid_cmd_time_ = now();
    progress_checker_->reset();
    publishZeroVelocity();
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
      "NAV2_DATA_UNAVAILABLE: Failed to obtain robot pose");
    return;
  }

  bool progress_ok = progress_checker_->check(pose);

  nav_2d_msgs::msg::Twist2D twist = getThresholdedTwist(odom_sub_->getTwist());

  geometry_msgs::msg::TwistStamped cmd_vel_2d;

  try {
    cmd_vel_2d =
      controllers_[current_controller_]->computeVelocityCommands(
      pose,
      nav_2d_utils::twist2Dto3D(twist),
      goal_checkers_[current_goal_checker_].get());
      last_valid_cmd_time_ = now();
      if (waiting_for_navigation_data_) {
        progress_checker_->reset();
        progress_ok = true;
        waiting_for_navigation_data_ = false;
      }
    } catch (nav2_core::PlannerException & e) {
    if (std::string(e.what()).find("NAV2_DATA_UNAVAILABLE:") == 0) {
      waiting_for_navigation_data_ = true;
      last_valid_cmd_time_ = now();
      progress_checker_->reset();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "%s", e.what());
      publishZeroVelocity();
      return;
    }
    if (failure_tolerance_ > 0 || failure_tolerance_ == -1.0) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000, "%s", e.what());
      cmd_vel_2d.twist.angular.x = 0;
      cmd_vel_2d.twist.angular.y = 0;
      cmd_vel_2d.twist.angular.z = 0;
      cmd_vel_2d.twist.linear.x = 0;
      cmd_vel_2d.twist.linear.y = 0;
      cmd_vel_2d.twist.linear.z = 0;
      cmd_vel_2d.header.frame_id = costmap_ros_->getBaseFrameID();
      cmd_vel_2d.header.stamp = now();
      if ((now() - last_valid_cmd_time_).seconds() > failure_tolerance_ &&
        failure_tolerance_ != -1.0)
      {
        throw nav2_core::PlannerException("Controller patience exceeded");
      }
    } else {
      throw nav2_core::PlannerException(e.what());
    }
  }

  std::shared_ptr<Action::Feedback> feedback = std::make_shared<Action::Feedback>();
  feedback->speed = std::hypot(cmd_vel_2d.twist.linear.x, cmd_vel_2d.twist.linear.y);

  // Find the closest pose to current pose on global path
  nav_msgs::msg::Path & current_path = current_path_;
  auto find_closest_pose_idx =
    [&pose, &current_path]() {
      size_t closest_pose_idx = 0;
      double curr_min_dist = std::numeric_limits<double>::max();
      for (size_t curr_idx = 0; curr_idx < current_path.poses.size(); ++curr_idx) {
        double curr_dist = nav2_util::geometry_utils::euclidean_distance(
          pose, current_path.poses[curr_idx]);
        if (curr_dist < curr_min_dist) {
          curr_min_dist = curr_dist;
          closest_pose_idx = curr_idx;
        }
      }
      return closest_pose_idx;
    };

  const size_t closest_path_idx = find_closest_pose_idx();
  feedback->distance_to_goal =
    nav2_util::geometry_utils::calculate_path_length(current_path_, closest_path_idx);
  action_server_->publish_feedback(feedback);

  const double robot_yaw = tf2::getYaw(pose.pose.orientation);
  const auto compute_local_path_heading_error =
    [&]() {
      if (current_path_.poses.empty()) {
        return 0.0;
      }

      size_t heading_idx = closest_path_idx;
      double accumulated = 0.0;
      while (heading_idx + 1 < current_path_.poses.size() && accumulated < 0.70) {
        accumulated += nav2_util::geometry_utils::euclidean_distance(
          current_path_.poses[heading_idx],
          current_path_.poses[heading_idx + 1]);
        heading_idx++;
      }

      const auto & target_pose = current_path_.poses[heading_idx];
      const double dx = target_pose.pose.position.x - pose.pose.position.x;
      const double dy = target_pose.pose.position.y - pose.pose.position.y;
      if (std::hypot(dx, dy) < 1e-3) {
        return 0.0;
      }

      return normalizeAngle(std::atan2(dy, dx) - robot_yaw);
    };
  const double path_heading_error = compute_local_path_heading_error();

  // 添加超声波分方向停障检测  已知经过门时，会触发225mm
  const double ULTRASONIC_STOP_THRESHOLD = 150.0; // mm
  {
      std::lock_guard<std::mutex> lock(ultrasonic_mutex_);
      if (latest_ultrasonic_ != nullptr && latest_ultrasonic_->data.size() >= 5) {
          double vx = cmd_vel_2d.twist.linear.x;
          if (vx > 0.01) { // 前进方向：检测1号和5号超声波 (index 0, 4)
              int f1 = latest_ultrasonic_->data[0];
              int f2 = latest_ultrasonic_->data[4];
              if ((1.0 < f1 && f1 < ULTRASONIC_STOP_THRESHOLD) || 
                  (1.0 < f2 && f2 < ULTRASONIC_STOP_THRESHOLD)) {
                  RCLCPP_WARN(get_logger(), "Ultrasonic obstacle too close in FRONT! Dists: %d, %d mm. Pausing.", f1, f2);
                  publishZeroVelocity();
                  return;
              }
              // RCLCPP_INFO(get_logger(), "Ultrasonic: u1 %.2f mm, u5 %.2f mm", f1, f2);
          } else if (vx < -0.01) { // 后退方向：检测2号, 3号, 4号超声波 (index 1, 2, 3)
              int b1 = latest_ultrasonic_->data[1];
              int b2 = latest_ultrasonic_->data[2];
              int b3 = latest_ultrasonic_->data[3];
              if ((1.0 < b1 && b1 < ULTRASONIC_STOP_THRESHOLD) || 
                  (1.0 < b2 && b2 < ULTRASONIC_STOP_THRESHOLD) ||
                  (1.0 < b3 && b3 < ULTRASONIC_STOP_THRESHOLD)) {
                  RCLCPP_WARN(get_logger(), "Ultrasonic obstacle too close in BACK! Dists: %d, %d, %d mm. Pausing.", b1, b2, b3);
                  publishZeroVelocity();
                  return;
              }
              // RCLCPP_INFO(get_logger(), "Ultrasonic: u2 %.2f mm, u3 %.2f mm, u4 %.2f mm", b1, b2, b3);
          }
      }
  }

  if (generic_realtime_avoidance_only_) {
    // 普通障碍交给 DWB 和代价地图；这里仅保留机器人正前方的近场紧急停车。
    bool emergency_front_obstacle = false;
    double emergency_x = 0.0;
    double emergency_y = 0.0;
    if (front_emergency_stop_enabled_) {
      std::lock_guard<std::mutex> lock(scan_mutex_);
      const double scan_age = latest_scan_ == nullptr ?
        std::numeric_limits<double>::infinity() :
        (now() - rclcpp::Time(latest_scan_->header.stamp)).seconds();
      if (latest_scan_ != nullptr && scan_age >= -0.05 && scan_age <= 0.5) {
        int consecutive_hits = 0;
        const double laser_cos_yaw = std::cos(laser_yaw_);
        const double laser_sin_yaw = std::sin(laser_yaw_);
        for (size_t i = 0; i < latest_scan_->ranges.size(); ++i) {
          const double range = latest_scan_->ranges[i];
          if (!std::isfinite(range) || range < latest_scan_->range_min ||
            range > latest_scan_->range_max)
          {
            consecutive_hits = 0;
            continue;
          }
          const double angle = latest_scan_->angle_min + i * latest_scan_->angle_increment;
          const double laser_x = range * std::cos(angle);
          double laser_y = range * std::sin(angle);
          if (laser_flip_y_) {
            laser_y = -laser_y;
          }
          const double base_x = laser_offset_x_ + laser_cos_yaw * laser_x -
            laser_sin_yaw * laser_y;
          const double base_y = laser_offset_y_ + laser_sin_yaw * laser_x +
            laser_cos_yaw * laser_y;
          if (base_x > 0.0 && base_x < front_emergency_stop_distance_ &&
            std::abs(base_y) < front_emergency_stop_lateral_margin_)
          {
            emergency_x = base_x;
            emergency_y = base_y;
            if (++consecutive_hits >= 3) {
              emergency_front_obstacle = true;
              break;
            }
          } else {
            consecutive_hits = 0;
          }
        }
      }
    }
    if (emergency_front_obstacle) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *this->get_clock(), 1000,
        "Emergency front stop: x_base=%.2f y_base=%.2f",
        emergency_x, emergency_y);
      publishZeroVelocity();
      return;
    }
    scene_mode_ = SCENE_OPEN;
    scene_progress_pose_valid_ = false;
    doorway_centerline_mode_active_ = false;
    doorway_centerline_heading_ = 0.0;
    doorway_transit_active_ = false;
    doorway_transit_heading_ = 0.0;
    setDoorwayTransitCollisionAllowance(false);
    doorway_escape_phase_ = 0;
    doorway_escape_direction_ = 0;
    if (!progress_ok) {
      throw nav2_core::PlannerException("Failed to make progress");
    }
    publishVelocity(cmd_vel_2d);
    return;
  }

  auto rear_clear_for_backup = [&]() {
    std::lock_guard<std::mutex> lock(ultrasonic_mutex_);
    if (latest_ultrasonic_ == nullptr || latest_ultrasonic_->data.size() < 5) {
      return true;
    }
    int b1 = latest_ultrasonic_->data[1];
    int b2 = latest_ultrasonic_->data[2];
    int b3 = latest_ultrasonic_->data[3];
    return !((1.0 < b1 && b1 < ULTRASONIC_STOP_THRESHOLD) ||
      (1.0 < b2 && b2 < ULTRASONIC_STOP_THRESHOLD) ||
      (1.0 < b3 && b3 < ULTRASONIC_STOP_THRESHOLD));
  };

  // 添加停障检测
  const double FRONT_STOP_DISTANCE = front_stop_base_distance_ + front_stop_speed_gain_ * feedback->speed;
  const double SIDE_HARD_STOP_DISTANCE = 0.24;
  const double ROBOT_BODY_HALF_WIDTH = 0.297805;
  const double ROBOT_BODY_WIDTH = 2.0 * ROBOT_BODY_HALF_WIDTH;
  const double ROBOT_SWEEP_HALF_WIDTH = ROBOT_BODY_HALF_WIDTH + 0.035;
  const double SIDE_CENTERING_DISTANCE = ROBOT_BODY_HALF_WIDTH + 0.12;
  const double SIDE_CENTERING_MIN_X = -0.05;
  const double SIDE_CENTERING_MAX_X = 0.72;
  const double SIDE_CENTERING_MIN_ABS_Y = 0.10;
  const double SIDE_CENTERING_MAX_ABS_Y = 0.55;
  const double DOORWAY_ASSIST_TARGET_DISTANCE = ROBOT_BODY_HALF_WIDTH + 0.08;
  const double DOORWAY_CENTER_ALIGN_MAX_WZ = 0.22;
  const double DOORWAY_CENTER_TRAVERSE_MIN_FRONT = 0.40;
  const double DOORWAY_CENTER_TRAVERSE_MAX_WZ = 0.16;
  const double DOORWAY_CENTERLINE_HOLD_SEC = 1.60;
  const double DOORWAY_CENTERLINE_SINGLE_SIDE_GAIN = 0.55;
  const double DOORWAY_ESCAPE_BACKUP_VX = 0.0;
  const double DOORWAY_ESCAPE_TURN_WZ = 0.180;
  const double DOORWAY_ESCAPE_BACKUP_SEC = 0.55;
  const double DOORWAY_ESCAPE_TURN_SEC = 0.85;
  const double DOORWAY_ESCAPE_COOLDOWN_SEC = 1.60;
  const double DOORWAY_CLASSIFY_MIN_OPENING = ROBOT_BODY_WIDTH + 0.06;
  const double DOORWAY_CLASSIFY_MAX_OPENING = 0.98;
  const double CORRIDOR_CLASSIFY_MAX_OPENING = 1.35;
  const double DOORWAY_GUIDANCE_PATH_ERROR_CLAMP = 0.65;
  const double WALL_FOLLOW_TARGET_DISTANCE = ROBOT_BODY_HALF_WIDTH + 0.13;
  const double WALL_FOLLOW_MIN_FRONT = 0.75;
  const double WALL_FOLLOW_GAIN = 0.90;
  const double WALL_FOLLOW_MAX_WZ = 0.10;
  const double WALL_FOLLOW_MIN_VX = 0.035;
  const double WALL_FOLLOW_MAX_VX = 0.060;
  const double WALL_BREAKAWAY_MIN_FRONT = 0.62;
  const double WALL_BREAKAWAY_HEADING = 0.35;
  const double WALL_BREAKAWAY_MAX_WZ = 0.30;
  const double WALL_BREAKAWAY_MIN_WZ = 0.20;
  const double WALL_BREAKAWAY_TIGHT_SIDE = ROBOT_BODY_HALF_WIDTH + 0.05;
  const double CORRIDOR_FOLLOW_MIN_VX = 0.065;
  const double CORRIDOR_FOLLOW_MAX_VX = 0.100;
  const double DOORWAY_ALIGN_Y_TOL_TIGHT = 0.04;
  const double DOORWAY_ALIGN_HEADING_TOL_TIGHT = 0.10;
  const double DOORWAY_ALIGN_ARC_VX = 0.025;
  const double DOORWAY_TRAVERSE_MIN_VX = 0.055;
  const double DOORWAY_TRAVERSE_MAX_VX = 0.075;
  const double DOORWAY_EXIT_COMMIT_MAX_LATERAL = 0.07;
  const double DOORWAY_EXIT_COMMIT_MAX_SIDE_DELTA = 0.12;
  const double DOORWAY_SINGLE_SIDE_NEAR_FRAME_DISTANCE = ROBOT_BODY_HALF_WIDTH + 0.12;
  const double DOORWAY_SINGLE_SIDE_NEAR_FRAME_MAX_WZ = 0.02;
  const double DOORWAY_SINGLE_SIDE_NEAR_FRAME_SAFE_VX = 0.045;
  const double DOORWAY_SINGLE_SIDE_HARD_ESCAPE_DISTANCE = ROBOT_BODY_HALF_WIDTH + 0.14;
  const double DOORWAY_SIDE_SOFT_GUARD_DISTANCE = ROBOT_BODY_HALF_WIDTH + 0.10;
  const double DOORWAY_SIDE_HARD_GUARD_DISTANCE = ROBOT_BODY_HALF_WIDTH + 0.045;
  const double DOORWAY_SIDE_GUARD_MIN_TURN = 0.04;
  const double DOORWAY_SIDE_GUARD_MAX_TURN = 0.16;
  const double DOORWAY_SIDE_GUARD_MAX_VX = 0.050;
  const double SCENE_STUCK_DISTANCE = 0.04;
  const double SCENE_STUCK_ANGLE = 0.10;
  const double SCENE_STUCK_TIMEOUT = 4.0;
  const int MIN_SIDE_SUPPORT_POINTS = 5;
  const double FORWARD_PATH_MIN_X = 0.08;
  const double LASER_OFFSET_X = laser_offset_x_;
  const double LASER_OFFSET_Y = laser_offset_y_;
  const double LASER_COS_YAW = std::cos(laser_yaw_);
  const double LASER_SIN_YAW = std::sin(laser_yaw_);
  const int MIN_STOP_CLUSTER_POINTS = 2;  // 斜角过门时激光打到门框可能有间隙，降低门槛

  std::lock_guard<std::mutex> lock(scan_mutex_);
  double min_dist = 100.0;
  if (latest_scan_ != nullptr) {
    const auto current_time = this->now();
    if (doorway_escape_until_.get_clock_type() != current_time.get_clock_type()) {
      doorway_escape_until_ = current_time;
    }
    if (doorway_escape_cooldown_until_.get_clock_type() != current_time.get_clock_type()) {
      doorway_escape_cooldown_until_ = current_time;
    }
    static rclcpp::Time scene_disentangle_until = current_time;
    static rclcpp::Time scene_disentangle_cooldown_until = current_time;
    static int scene_disentangle_direction = 1;
    if (scene_disentangle_until.get_clock_type() != current_time.get_clock_type()) {
      scene_disentangle_until = current_time;
    }
    if (scene_disentangle_cooldown_until.get_clock_type() != current_time.get_clock_type()) {
      scene_disentangle_cooldown_until = current_time;
    }
    if (doorway_centerline_until_.get_clock_type() != current_time.get_clock_type()) {
      doorway_centerline_until_ = current_time;
    }

    // 判断latest_scan_时间戳是否过旧，500ms以上就认为数据过旧了，可能是雷达断开了连接或者数据没有更新了
    rclcpp::Time scan_time = latest_scan_->header.stamp;
    auto time_diff = current_time - scan_time;
    if (time_diff.seconds() > 0.5) {
      RCLCPP_WARN(get_logger(), "Scan data is too old! Stopping the robot.");
      publishZeroVelocity();
      return;
    }

    auto start_doorway_escape = [&](int direction, bool front_blocked = false) {
      doorway_escape_direction_ = direction;
      // When the door frame is ahead, backing only repeats the same frontal view.
      // Rotate in place first so the scan can rediscover the opening.
      if (!front_blocked && rear_clear_for_backup()) {
        doorway_escape_phase_ = 1;
        doorway_escape_until_ =
          current_time + rclcpp::Duration::from_seconds(DOORWAY_ESCAPE_BACKUP_SEC);
        cmd_vel_2d.twist.linear.x = DOORWAY_ESCAPE_BACKUP_VX;
        cmd_vel_2d.twist.angular.z = 0.0;
      } else {
        doorway_escape_phase_ = 2;
        doorway_escape_until_ =
          current_time + rclcpp::Duration::from_seconds(DOORWAY_ESCAPE_TURN_SEC);
        cmd_vel_2d.twist.linear.x = 0.0;
        cmd_vel_2d.twist.angular.z =
          doorway_escape_direction_ * (front_blocked ? 0.26 : DOORWAY_ESCAPE_TURN_WZ);
      }
    };
    auto run_scene_disentangle = [&](bool front_blocked = false) {
      if (current_time >= scene_disentangle_until) {
        return false;
      }
      auto disentangle_cmd = cmd_vel_2d;
      if (front_blocked) {
        disentangle_cmd.twist.linear.x = 0.0;
        disentangle_cmd.twist.angular.z = scene_disentangle_direction * 0.24;
      } else {
        disentangle_cmd.twist.linear.x = 0.0;
        disentangle_cmd.twist.angular.z = scene_disentangle_direction * 0.16;
      }
      RCLCPP_INFO_THROTTLE(
        get_logger(), *this->get_clock(), 800,
        "Scene disentangle window active: vx=%.2f wz=%.2f reverse=0",
        disentangle_cmd.twist.linear.x,
        disentangle_cmd.twist.angular.z);
      publishVelocity(disentangle_cmd);
      return true;
    };
    auto trigger_scene_disentangle_or_escape = [&](int direction, bool front_blocked = false) {
      if (run_scene_disentangle(front_blocked)) {
        return true;
      }
      if (current_time >= scene_disentangle_cooldown_until) {
        scene_disentangle_direction = direction;
        scene_disentangle_until = current_time + rclcpp::Duration::from_seconds(0.9);
        scene_disentangle_cooldown_until = current_time + rclcpp::Duration::from_seconds(5.0);
        return run_scene_disentangle(front_blocked);
      }
      start_doorway_escape(direction, front_blocked);
      return false;
    };

    if (doorway_escape_phase_ != 0) {
      auto escape_cmd = cmd_vel_2d;
      if (current_time < doorway_escape_until_) {
        if (doorway_escape_phase_ == 1) {
          if (rear_clear_for_backup()) {
            escape_cmd.twist.linear.x = DOORWAY_ESCAPE_BACKUP_VX;
            escape_cmd.twist.angular.z = 0.0;
            RCLCPP_WARN_THROTTLE(
              get_logger(), *this->get_clock(), 1000,
              "Doorway escape phase 1: holding before rotation; reverse disabled");
          } else {
            doorway_escape_phase_ = 2;
            doorway_escape_until_ =
              current_time + rclcpp::Duration::from_seconds(DOORWAY_ESCAPE_TURN_SEC);
            escape_cmd.twist.linear.x = 0.0;
            escape_cmd.twist.angular.z =
              doorway_escape_direction_ * DOORWAY_ESCAPE_TURN_WZ;
            RCLCPP_WARN(
              get_logger(),
              "Doorway escape backup skipped because rear ultrasonic is blocked; rotating instead.");
          }
        } else {
          escape_cmd.twist.linear.x = 0.0;
          escape_cmd.twist.angular.z =
            doorway_escape_direction_ * DOORWAY_ESCAPE_TURN_WZ;
          RCLCPP_WARN_THROTTLE(
            get_logger(), *this->get_clock(), 1000,
            "Doorway escape phase 2: rotating away from close side obstacle, dir=%d",
            doorway_escape_direction_);
        }
        publishVelocity(escape_cmd);
        return;
      }

      if (doorway_escape_phase_ == 1) {
        doorway_escape_phase_ = 2;
        doorway_escape_until_ =
          current_time + rclcpp::Duration::from_seconds(DOORWAY_ESCAPE_TURN_SEC);
        escape_cmd.twist.linear.x = 0.0;
        escape_cmd.twist.angular.z =
          doorway_escape_direction_ * DOORWAY_ESCAPE_TURN_WZ;
        publishVelocity(escape_cmd);
        return;
      }

      doorway_escape_cooldown_until_ =
        current_time + rclcpp::Duration::from_seconds(DOORWAY_ESCAPE_COOLDOWN_SEC);
      doorway_escape_phase_ = 0;
      doorway_escape_direction_ = 0;
    }

    double vx = cmd_vel_2d.twist.linear.x;
    int consecutive_hits = 0;
    double hit_dist = 0.0;
    //double hit_angle = 0.0;
    //double hit_range = 0.0;
    //double hit_x = 0.0;
    //double hit_y = 0.0;
    double hit_thresh = 0.0;
    
    bool close_obstacle_in_path = false;
    double close_obstacle_x_base = 0.0;
    double close_obstacle_y_base = 0.0;
    double close_obstacle_dist = 0.0;
    double close_obstacle_thresh = 0.0;

    double min_left_clearance = std::numeric_limits<double>::infinity();
    double min_right_clearance = std::numeric_limits<double>::infinity();
    double min_front_path_clearance = std::numeric_limits<double>::infinity();
    double left_edge_x = std::numeric_limits<double>::quiet_NaN();
    double left_edge_y = std::numeric_limits<double>::quiet_NaN();
    double right_edge_x = std::numeric_limits<double>::quiet_NaN();
    double right_edge_y = std::numeric_limits<double>::quiet_NaN();
    int left_support_count = 0;
    int right_support_count = 0;
    for (size_t i = 0; i < latest_scan_->ranges.size(); ++i) {
      double range = latest_scan_->ranges[i];
      if (!std::isfinite(range) || 
          range < latest_scan_->range_min || 
          range > latest_scan_->range_max) {
        consecutive_hits = 0;
        continue;
      }
      
      double angle = latest_scan_->angle_min + i * latest_scan_->angle_increment;
      
      if (range < min_dist) {
        min_dist = range;
      }

      // 计算相对于雷达的位置
      double x = range * std::cos(angle);
      double y = range * std::sin(angle);
      if (laser_flip_y_) {
        y = -y;
      }
      
      double stop_thresh = SIDE_HARD_STOP_DISTANCE;
      double vtheta = cmd_vel_2d.twist.angular.z;
      
      // 判定障碍物是否在当前运动轨迹的扫掠范围内 (Swept Path)
      bool in_path = false;
      double x_base = LASER_OFFSET_X + LASER_COS_YAW * x - LASER_SIN_YAW * y;
      double y_base = LASER_OFFSET_Y + LASER_SIN_YAW * x + LASER_COS_YAW * y;
      double dist_to_robot = std::hypot(x_base, y_base);
      double abs_y_base = std::abs(y_base);

      if (dist_to_robot < 0.4 && std::abs(angle) > 1.57) {
        // 说明是机器人内部的点，过滤(取0.4m是为了考虑雷达安装位置和测量误差)
        consecutive_hits = 0;
        continue;
      }

      // 窄门/走廊内的脱困：侧边门框进入软阈值时不继续向前蹭墙，
      // 而是触发“先后退、再向远离障碍物方向旋转”的两段式调整。
      bool in_side_centering_region =
        x_base > SIDE_CENTERING_MIN_X &&
        x_base < SIDE_CENTERING_MAX_X &&
        abs_y_base > SIDE_CENTERING_MIN_ABS_Y &&
        abs_y_base < SIDE_CENTERING_MAX_ABS_Y;
      if (vx >= -0.01 && in_side_centering_region) {
        if (y_base > 0.0) {
          left_support_count++;
          if (abs_y_base < min_left_clearance) {
            min_left_clearance = abs_y_base;
            left_edge_x = x_base;
            left_edge_y = y_base;
          }
        } else {
          right_support_count++;
          if (abs_y_base < min_right_clearance) {
            min_right_clearance = abs_y_base;
            right_edge_x = x_base;
            right_edge_y = y_base;
          }
        }
      }

      if (std::abs(vtheta) < 0.01) {
          // 接近直线运动
          if (vx > 0.01 && x > FORWARD_PATH_MIN_X &&
              x_base > 0 && std::abs(y_base) < ROBOT_SWEEP_HALF_WIDTH) {
              in_path = true;
          }
      } else { 
          // 曲线运动：计算到瞬时转弯圆弧的距离
          double R = vx / vtheta;
          // ICR坐标在机器人坐标系下为 (0, R)
          double dist_to_icr = std::hypot(x_base, y_base - R);
          double dist_to_arc = std::abs(dist_to_icr - std::abs(R));
          // 如果在前进方向且距离圆弧轨迹在机器人半径内，则视为路径上障碍
          if (vx > 0.01 && x > FORWARD_PATH_MIN_X &&
              x_base > 0 && dist_to_arc < ROBOT_SWEEP_HALF_WIDTH) {
              in_path = true;
          }
      }

      if (in_path) {
          stop_thresh = FRONT_STOP_DISTANCE;
      }

      if (x_base > FORWARD_PATH_MIN_X && x_base < 0.90 &&
        abs_y_base < (ROBOT_SWEEP_HALF_WIDTH + 0.06))
      {
        min_front_path_clearance = std::min(min_front_path_clearance, dist_to_robot);
      }

      if (dist_to_robot < stop_thresh) {
        if (consecutive_hits == 0) {
          hit_dist = dist_to_robot;
          //hit_angle = angle;
          //hit_range = range;
          //hit_x = x;
          //hit_y = y;
          hit_thresh = stop_thresh;
        }
        consecutive_hits++;
        if (consecutive_hits >= MIN_STOP_CLUSTER_POINTS) {
          /*
          RCLCPP_WARN(
            get_logger(),
            "Obstacle cluster too close! Stopping the robot. hits:%d dist_to_robot: %.2f m, angle: %.2f, (range:%.2f, x:%.2f, y:%.2f), thresh: %.2f, vx: %.2f",
            consecutive_hits, hit_dist, hit_angle, hit_range, hit_x, hit_y, hit_thresh, vx);
          publishZeroVelocity();
          return;
	  */
	  close_obstacle_in_path = true;
	  close_obstacle_x_base = x_base;
	  close_obstacle_y_base = y_base;
	  close_obstacle_dist = hit_dist;
	  close_obstacle_thresh = hit_thresh;
	  RCLCPP_WARN_THROTTLE(
	    get_logger(), *this->get_clock(), 1000,
	    "Obstacle cluster too close, defer stop until scene classification. hits:%d dist:%.2f thresh:%.2f x_base:%.2f y_base:%.2f vx:%.2f",
	     consecutive_hits, close_obstacle_dist, close_obstacle_thresh, 
	     close_obstacle_x_base, close_obstacle_y_base, vx);
	  break;
        }
      } else {
        consecutive_hits = 0;
      }
    }

    const bool left_close = std::isfinite(min_left_clearance) &&
      min_left_clearance < SIDE_CENTERING_DISTANCE;
    const bool right_close = std::isfinite(min_right_clearance) &&
      min_right_clearance < SIDE_CENTERING_DISTANCE;
    const bool side_close = left_close || right_close;

    const bool escape_cooldown_active = current_time < doorway_escape_cooldown_until_;
    const double front_path_clearance = std::isfinite(min_front_path_clearance) ?
      min_front_path_clearance : 10.0;
    const bool both_sides_visible =
      std::isfinite(min_left_clearance) && std::isfinite(min_right_clearance);
    const double doorway_opening = both_sides_visible ?
      (min_left_clearance + min_right_clearance) : std::numeric_limits<double>::infinity();
    const double doorway_center_x = both_sides_visible ?
      0.5 * (left_edge_x + right_edge_x) : std::numeric_limits<double>::quiet_NaN();
    const double doorway_center_y = both_sides_visible ?
      0.5 * (left_edge_y + right_edge_y) : std::numeric_limits<double>::quiet_NaN();
    const double doorway_center_heading = both_sides_visible ?
      std::atan2(doorway_center_y, std::max(doorway_center_x, 0.05)) : 0.0;
    const bool single_side_visible =
      std::isfinite(min_left_clearance) != std::isfinite(min_right_clearance);
    const double side_clearance_delta = both_sides_visible ?
      std::abs(min_left_clearance - min_right_clearance) : 0.0;

    const bool doorway_geometry_candidate =
      both_sides_visible &&
      left_support_count >= MIN_SIDE_SUPPORT_POINTS &&
      right_support_count >= MIN_SIDE_SUPPORT_POINTS &&
      doorway_opening >= DOORWAY_CLASSIFY_MIN_OPENING &&
      doorway_opening <= DOORWAY_CLASSIFY_MAX_OPENING &&
      std::isfinite(doorway_center_x) &&
      doorway_center_x > 0.20 &&
      doorway_center_x < 1.25;
    const bool doorway_candidate_raw =
      doorway_geometry_candidate &&
      front_path_clearance > 0.38;
    const bool corridor_candidate =
      both_sides_visible &&
      left_support_count >= MIN_SIDE_SUPPORT_POINTS &&
      right_support_count >= MIN_SIDE_SUPPORT_POINTS &&
      doorway_opening > DOORWAY_CLASSIFY_MAX_OPENING &&
      doorway_opening < CORRIDOR_CLASSIFY_MAX_OPENING &&
      side_clearance_delta < 0.18 &&
      front_path_clearance > 0.70;
    const bool wall_follow_left =
      left_close &&
      !right_close &&
      left_support_count >= MIN_SIDE_SUPPORT_POINTS &&
      front_path_clearance > WALL_FOLLOW_MIN_FRONT &&
      std::abs(path_heading_error) < 0.25 &&
      !doorway_geometry_candidate &&
      !doorway_centerline_mode_active_;
    const bool wall_follow_right =
      right_close &&
      !left_close &&
      right_support_count >= MIN_SIDE_SUPPORT_POINTS &&
      front_path_clearance > WALL_FOLLOW_MIN_FRONT &&
      std::abs(path_heading_error) < 0.25 && 
      !doorway_geometry_candidate &&
      !doorway_centerline_mode_active_;

    // Lateral hits on the door jamb (not dead ahead). Do not use an extreme |y|
    // threshold like 0.80 m — that made this condition almost never true so
    // doorway side returns were classified as frontal stops.
    const bool near_obstacle_is_side_frame =
      close_obstacle_in_path &&
      close_obstacle_x_base > 0.12 &&
      std::abs(close_obstacle_y_base) >
      std::max(0.10, ROBOT_BODY_HALF_WIDTH - doorway_side_frame_y_margin_);
    
    const bool near_obstacle_can_be_door_context =
      close_obstacle_in_path &&
      near_obstacle_is_side_frame &&
      (doorway_candidate_raw || corridor_candidate || doorway_centerline_mode_active_ ||
      doorway_transit_active_);

    static int frontal_stop_streak = 0;
    static rclcpp::Time frontal_yield_until = current_time;
    static rclcpp::Time frontal_yield_cooldown_until = current_time;
    static int frontal_yield_direction = 0;
    if (frontal_yield_until.get_clock_type() != current_time.get_clock_type()) {
      frontal_yield_until = current_time;
    }
    if (frontal_yield_cooldown_until.get_clock_type() != current_time.get_clock_type()) {
      frontal_yield_cooldown_until = current_time;
    }
    const bool frontal_yield_active = current_time < frontal_yield_until;
    const bool frontal_yield_cooldown_active = current_time < frontal_yield_cooldown_until;
    const bool single_left_near_only =
      std::isfinite(min_left_clearance) &&
      !std::isfinite(min_right_clearance) &&
      min_left_clearance < 0.14;
    const bool single_right_near_only =
      !std::isfinite(min_left_clearance) &&
      std::isfinite(min_right_clearance) &&
      min_right_clearance < 0.14;
    const bool single_side_near_block = single_left_near_only || single_right_near_only;
    const bool borderline_front_block =
      close_obstacle_dist > 0.33 &&
      front_path_clearance > 0.30;
    const bool single_side_corner_frame =
      close_obstacle_in_path &&
      single_side_visible &&
      side_close &&
      close_obstacle_x_base > 0.18 &&
      close_obstacle_x_base < 0.58 &&
      std::abs(close_obstacle_y_base) > 0.09 &&
      std::abs(close_obstacle_y_base) < (ROBOT_SWEEP_HALF_WIDTH + 0.04) &&
      close_obstacle_dist > 0.30 &&
      front_path_clearance > 0.30;
    if (close_obstacle_in_path && !near_obstacle_can_be_door_context) {
      if (single_side_corner_frame) {
        const bool obstacle_on_left =
          close_obstacle_y_base > 0.0 ||
          (std::isfinite(min_left_clearance) && !std::isfinite(min_right_clearance));
        const int yield_direction = obstacle_on_left ? -1 : 1;
        const double side_clearance = obstacle_on_left ?
          min_left_clearance : min_right_clearance;
        const bool side_is_tight =
          !std::isfinite(side_clearance) ||
          side_clearance < (ROBOT_BODY_HALF_WIDTH - 0.12) ||
          close_obstacle_dist < 0.36;
        const double side_error = std::isfinite(side_clearance) ?
          std::max(0.0, 0.20 - side_clearance) : 0.04;
        auto yield_cmd = cmd_vel_2d;
        yield_cmd.twist.linear.x = side_is_tight ? 0.0 :
          std::clamp(std::min(cmd_vel_2d.twist.linear.x, 0.04), 0.025, 0.04);
        yield_cmd.twist.angular.z = yield_direction *
          std::clamp(0.14 + 1.0 * side_error, 0.14, 0.24);
        frontal_stop_streak = 0;
        progress_checker_->reset();
        RCLCPP_WARN_THROTTLE(
          get_logger(), *this->get_clock(), 1000,
          "Single-side doorframe corner yield. side=%s clearance=%.2f dist=%.2f front=%.2f x_base=%.2f y_base=%.2f vx=%.2f wz=%.2f",
          obstacle_on_left ? "left" : "right",
          std::isfinite(side_clearance) ? side_clearance : -1.0,
          close_obstacle_dist,
          front_path_clearance,
          close_obstacle_x_base,
          close_obstacle_y_base,
          yield_cmd.twist.linear.x,
          yield_cmd.twist.angular.z);
        publishVelocity(yield_cmd);
        return;
      }
      frontal_stop_streak++;
      if (
        !frontal_yield_active &&
        !frontal_yield_cooldown_active &&
        single_side_near_block &&
        borderline_front_block &&
        frontal_stop_streak >= 8)
      {
        frontal_yield_direction = single_left_near_only ? -1 : 1;
        frontal_yield_until = current_time + rclcpp::Duration::from_seconds(0.8);
        frontal_yield_cooldown_until = current_time + rclcpp::Duration::from_seconds(6.0);
      }
      if (frontal_yield_active) {
        auto yield_cmd = cmd_vel_2d;
        yield_cmd.twist.linear.x = 0.04;
        yield_cmd.twist.angular.z = frontal_yield_direction * 0.12;
        RCLCPP_WARN_THROTTLE(
          get_logger(), *this->get_clock(), 1000,
          "Frontal-stop yield window active. streak=%d dist=%.2f front=%.2f left=%.2f right=%.2f vx=%.2f wz=%.2f",
          frontal_stop_streak,
          close_obstacle_dist,
          front_path_clearance,
          std::isfinite(min_left_clearance) ? min_left_clearance : -1.0,
          std::isfinite(min_right_clearance) ? min_right_clearance : -1.0,
          yield_cmd.twist.linear.x,
          yield_cmd.twist.angular.z);
        publishVelocity(yield_cmd);
        return;
      }
      RCLCPP_WARN(
        get_logger(),
        "Confirmed frontal obstacle after scene classification. Stop. dist=%.2f thresh=%.2f x_base=%.2f y_base=%.2f front=%.2f left=%.2f right=%.2f",
        close_obstacle_dist, close_obstacle_thresh, close_obstacle_x_base, close_obstacle_y_base,
        front_path_clearance,
        std::isfinite(min_left_clearance) ? min_left_clearance : -1.0,
        std::isfinite(min_right_clearance) ? min_right_clearance : -1.0);
      publishZeroVelocity();
      return;
    }
    frontal_stop_streak = 0;

    if (near_obstacle_can_be_door_context) {
      RCLCPP_INFO_THROTTLE(
        get_logger(), *this->get_clock(), 1000,
        "Near side-frame obstacle ignored in doorway/corridor context. dist=%.2f x_base=%.2f y_base=%.2f opening=%.2f front=%.2f",
        close_obstacle_dist, close_obstacle_x_base, close_obstacle_y_base,
        std::isfinite(doorway_opening) ? doorway_opening : -1.0,
        front_path_clearance);
    }

    const bool dead_end_candidate =
      front_path_clearance < 0.34 &&
      !doorway_candidate_raw &&
      !corridor_candidate &&
      (side_close || min_dist < 0.40);

    if (doorway_candidate_raw) {
      doorway_centerline_mode_active_ = true;
      doorway_centerline_heading_ = doorway_center_heading;
      doorway_centerline_until_ =
        current_time + rclcpp::Duration::from_seconds(DOORWAY_CENTERLINE_HOLD_SEC);
    } else if (
      doorway_centerline_mode_active_ &&
      current_time >= doorway_centerline_until_)
    {
      doorway_centerline_mode_active_ = false;
      doorway_centerline_heading_ = 0.0;
    }

    double single_side_assist_error = 0.0;
    if (std::isfinite(min_left_clearance) && !std::isfinite(min_right_clearance)) {
      single_side_assist_error = min_left_clearance - DOORWAY_ASSIST_TARGET_DISTANCE;
    } else if (std::isfinite(min_right_clearance) && !std::isfinite(min_left_clearance)) {
      single_side_assist_error = DOORWAY_ASSIST_TARGET_DISTANCE - min_right_clearance;
    }

    const bool doorway_traverse_locked =
      scene_mode_ == SCENE_DOOR_TRAVERSE &&
      current_time < scene_mode_until_ &&
      front_path_clearance > DOORWAY_CENTER_TRAVERSE_MIN_FRONT &&
      (both_sides_visible || single_side_visible);
    const bool doorway_context_active =
      doorway_candidate_raw ||
      doorway_traverse_locked ||
      (doorway_centerline_mode_active_ && front_path_clearance > 0.38) ||
      doorway_transit_active_;

    double doorway_guidance_heading = doorway_centerline_mode_active_ ?
      doorway_centerline_heading_ : doorway_center_heading;
    if (doorway_centerline_mode_active_ && single_side_visible) {
      doorway_guidance_heading +=
        DOORWAY_CENTERLINE_SINGLE_SIDE_GAIN * single_side_assist_error;
    }
    doorway_guidance_heading = normalizeAngle(
      0.82 * doorway_guidance_heading +
      0.18 * std::clamp(
        path_heading_error,
        -DOORWAY_GUIDANCE_PATH_ERROR_CLAMP,
        DOORWAY_GUIDANCE_PATH_ERROR_CLAMP));
    const double doorway_lateral_error = std::isfinite(doorway_center_y) ?
      doorway_center_y : single_side_assist_error;

    auto apply_doorway_side_guard = [&](geometry_msgs::msg::TwistStamped & guarded_cmd,
      const char * scene_label) {
      const bool left_guard = std::isfinite(min_left_clearance) &&
        min_left_clearance < DOORWAY_SIDE_SOFT_GUARD_DISTANCE;
      const bool right_guard = std::isfinite(min_right_clearance) &&
        min_right_clearance < DOORWAY_SIDE_SOFT_GUARD_DISTANCE;
      if (!left_guard && !right_guard) {
        return false;
      }

      const bool balanced_two_sides =
        left_guard && right_guard &&
        std::abs(min_left_clearance - min_right_clearance) < 0.04;
      if (balanced_two_sides) {
        guarded_cmd.twist.linear.x = std::min(
          guarded_cmd.twist.linear.x, DOORWAY_SIDE_GUARD_MAX_VX);
        guarded_cmd.twist.angular.z = std::clamp(guarded_cmd.twist.angular.z, -0.06, 0.06);
        RCLCPP_WARN_THROTTLE(
          get_logger(), *this->get_clock(), 1000,
          "Doorway side guard balanced: scene=%s left=%.2f right=%.2f vx=%.2f wz=%.2f",
          scene_label,
          min_left_clearance,
          min_right_clearance,
          guarded_cmd.twist.linear.x,
          guarded_cmd.twist.angular.z);
        return true;
      }

      const bool guard_left =
        left_guard && (!right_guard || min_left_clearance <= min_right_clearance);
      const double side_clearance = guard_left ? min_left_clearance : min_right_clearance;
      const double side_error =
        std::max(0.0, DOORWAY_SIDE_SOFT_GUARD_DISTANCE - side_clearance);
      const double guard_turn = std::clamp(
        DOORWAY_SIDE_GUARD_MIN_TURN + 0.9 * side_error,
        DOORWAY_SIDE_GUARD_MIN_TURN,
        DOORWAY_SIDE_GUARD_MAX_TURN);

      guarded_cmd.twist.linear.x = std::min(
        guarded_cmd.twist.linear.x,
        side_clearance < DOORWAY_SIDE_HARD_GUARD_DISTANCE ?
        0.025 : DOORWAY_SIDE_GUARD_MAX_VX);
      if (guard_left) {
        // Left frame is close: only allow a rightward correction.
        guarded_cmd.twist.angular.z = std::min(guarded_cmd.twist.angular.z, -guard_turn);
      } else {
        // Right frame is close: only allow a leftward correction.
        guarded_cmd.twist.angular.z = std::max(guarded_cmd.twist.angular.z, guard_turn);
      }
      RCLCPP_WARN_THROTTLE(
        get_logger(), *this->get_clock(), 1000,
        "Doorway side guard: scene=%s close=%s clearance=%.2f left=%.2f right=%.2f vx=%.2f wz=%.2f",
        scene_label,
        guard_left ? "left" : "right",
        side_clearance,
        std::isfinite(min_left_clearance) ? min_left_clearance : -1.0,
        std::isfinite(min_right_clearance) ? min_right_clearance : -1.0,
        guarded_cmd.twist.linear.x,
        guarded_cmd.twist.angular.z);
      return true;
    };
   
    //
    const bool doorway_exit_commit_candidate =
      doorway_candidate_raw &&
      std::isfinite(doorway_center_x) &&
      doorway_center_x > 0.30 &&
      front_path_clearance > 0.50 &&
      std::abs(doorway_lateral_error) < DOORWAY_EXIT_COMMIT_MAX_LATERAL &&
      side_clearance_delta < DOORWAY_EXIT_COMMIT_MAX_SIDE_DELTA &&
      std::abs(path_heading_error) < 0.35;

    //

    const bool doorway_align_needed =
      doorway_candidate_raw &&
      !doorway_exit_commit_candidate && 
      std::isfinite(doorway_center_x) &&
      doorway_center_x > 0.30 &&
      (
      std::abs(doorway_lateral_error) > DOORWAY_ALIGN_Y_TOL_TIGHT ||
      std::abs(doorway_guidance_heading) > DOORWAY_ALIGN_HEADING_TOL_TIGHT
      );
    // Force a pure heading/centerline align before crossing doorway.
    const bool doorway_pre_align_needed =
      doorway_candidate_raw &&
      std::isfinite(doorway_center_x) &&
      doorway_center_x > 0.45 &&
      doorway_center_x < 1.60 &&
      (
      std::abs(doorway_lateral_error) > 0.05 ||
      std::abs(doorway_guidance_heading) > 0.12
      );

    // Exit-door commit mode:
    // When the robot is already inside a physically passable doorway and the front is clear,
    // do NOT keep doing zero-vx yaw alignment.  In this situation the safest action is to
    // keep moving forward with only a very small centering correction.  This prevents the
    // repeated pattern seen in logs:
    //   doorway_align vx=0.00 wz=... -> doorway_traverse -> doorway_align ... -> escape
    const bool doorway_exit_commit =
      doorway_candidate_raw &&
      both_sides_visible &&
      std::isfinite(doorway_center_x) &&
      std::isfinite(doorway_opening) &&
      doorway_center_x > 0.45 &&
      doorway_center_x < 0.95 &&
      doorway_opening > (ROBOT_BODY_WIDTH + 0.12) &&
      doorway_opening < 1.05 &&
      front_path_clearance > 0.60 &&
      side_clearance_delta < DOORWAY_EXIT_COMMIT_MAX_SIDE_DELTA &&
      std::abs(doorway_lateral_error) < DOORWAY_EXIT_COMMIT_MAX_LATERAL;

    auto clear_scene_tracking = [&]() {
      scene_mode_ = SCENE_OPEN;
      scene_progress_pose_valid_ = false;
    };
    auto arm_scene = [&](int mode, double hold_sec, double timeout_sec) {
      if (scene_mode_ != mode || !scene_progress_pose_valid_) {
        scene_progress_pose_ = pose;
        scene_progress_pose_valid_ = true;
        scene_progress_deadline_ =
          current_time + rclcpp::Duration::from_seconds(timeout_sec);
      }
      scene_mode_ = mode;
      scene_mode_until_ = current_time + rclcpp::Duration::from_seconds(hold_sec);
      progress_checker_->reset();
    };
    auto scene_stuck = [&](double timeout_sec) {
      progress_checker_->reset();
      if (!scene_progress_pose_valid_) {
        scene_progress_pose_ = pose;
        scene_progress_pose_valid_ = true;
        scene_progress_deadline_ =
          current_time + rclcpp::Duration::from_seconds(timeout_sec);
        return false;
      }

      const double dx = pose.pose.position.x - scene_progress_pose_.pose.position.x;
      const double dy = pose.pose.position.y - scene_progress_pose_.pose.position.y;
      const double dyaw = normalizeAngle(
        tf2::getYaw(pose.pose.orientation) -
        tf2::getYaw(scene_progress_pose_.pose.orientation));
      if (std::hypot(dx, dy) > SCENE_STUCK_DISTANCE ||
        std::abs(dyaw) > SCENE_STUCK_ANGLE)
      {
        scene_progress_pose_ = pose;
        scene_progress_deadline_ =
          current_time + rclcpp::Duration::from_seconds(timeout_sec);
        return false;
      }

      return current_time >= scene_progress_deadline_;
    };
    auto choose_recovery_direction = [&]() {
      if (both_sides_visible && std::isfinite(min_left_clearance) &&
        std::isfinite(min_right_clearance) &&
        std::abs(min_left_clearance - min_right_clearance) > 0.03)
      {
        return min_left_clearance > min_right_clearance ? 1 : -1;
      }
      if (std::isfinite(min_left_clearance) && !std::isfinite(min_right_clearance)) {
        return -1;
      }
      if (std::isfinite(min_right_clearance) && !std::isfinite(min_left_clearance)) {
        return 1;
      }
      return path_heading_error >= 0.0 ? 1 : -1;
    };

    const int recovery_direction = choose_recovery_direction();
    const bool front_blocked_for_door = front_path_clearance < 0.42;

    // Misaligned approach: only one jamb visible and the frame is ahead. Rotate to
    // rediscover the opening instead of repeating small forward/back adjustments.
    const bool door_search_rotate_needed =
      !doorway_candidate_raw &&
      !corridor_candidate &&
      !doorway_transit_active_ &&
      front_blocked_for_door &&
      min_dist < 0.55 &&
      (side_close || single_side_visible) &&
      std::abs(path_heading_error) < 1.0 &&
      feedback->distance_to_goal > 0.35;
    if (door_search_rotate_needed && !escape_cooldown_active) {
      cmd_vel_2d.twist.linear.x = 0.0;
      cmd_vel_2d.twist.angular.z = recovery_direction * 0.28;
      RCLCPP_INFO_THROTTLE(
        get_logger(), *this->get_clock(), 800,
        "Scene door_search_rotate: front=%.2f left=%.2f right=%.2f path=%.2f wz=%.2f",
        front_path_clearance,
        std::isfinite(min_left_clearance) ? min_left_clearance : -1.0,
        std::isfinite(min_right_clearance) ? min_right_clearance : -1.0,
        path_heading_error,
        cmd_vel_2d.twist.angular.z);
      publishVelocity(cmd_vel_2d);
      return;
    }

    // Once a real, passable doorway has been observed, keep one centerline controller in
    // charge until the body has crossed it. This prevents align/traverse toggling while
    // the two jamb returns fluctuate from scan to scan.
    const bool doorway_transit_entry =
      doorway_candidate_raw &&
      doorway_opening >= doorway_transit_min_opening_ &&
      doorway_center_x > 0.30 &&
      doorway_center_x < 1.05 &&
      front_path_clearance > doorway_transit_min_front_clearance_;
    if (doorway_transit_entry) {
      doorway_transit_active_ = true;
      doorway_transit_heading_ = doorway_center_heading;
      doorway_transit_until_ =
        current_time + rclcpp::Duration::from_seconds(doorway_transit_hold_sec_);
      setDoorwayTransitCollisionAllowance(true);
    } else if (doorway_transit_active_ && current_time >= doorway_transit_until_) {
      doorway_transit_active_ = false;
      doorway_transit_heading_ = 0.0;
      setDoorwayTransitCollisionAllowance(false);
    }

    const bool doorway_transit_locked =
      doorway_transit_active_ &&
      current_time < doorway_transit_until_ &&
      front_path_clearance > 0.34;

    // Hard doorway safety gate:
    // If only one side is visible and that side is already too close, do not
    // continue normal doorway tracking. Force escape behavior first.
    const bool single_left_too_close =
      std::isfinite(min_left_clearance) &&
      !std::isfinite(min_right_clearance) &&
      min_left_clearance < DOORWAY_SINGLE_SIDE_HARD_ESCAPE_DISTANCE;
    const bool single_right_too_close =
      !std::isfinite(min_left_clearance) &&
      std::isfinite(min_right_clearance) &&
      min_right_clearance < DOORWAY_SINGLE_SIDE_HARD_ESCAPE_DISTANCE;
    const bool hard_escape_front_blocked =
      front_path_clearance < 0.52 || close_obstacle_in_path;
    static rclcpp::Time last_single_side_hard_escape_time = current_time;
    const bool hard_escape_rate_limited =
      (current_time - last_single_side_hard_escape_time) <
      rclcpp::Duration::from_seconds(2.0);
    if (
      doorway_context_active &&
      single_side_visible &&
      (single_left_too_close || single_right_too_close) &&
      hard_escape_front_blocked &&
      !hard_escape_rate_limited &&
      !escape_cooldown_active)
    {
      last_single_side_hard_escape_time = current_time;
      clear_scene_tracking();
      start_doorway_escape(recovery_direction, front_blocked_for_door);
      RCLCPP_WARN(
        get_logger(),
        "Scene recovery: single-side hard-escape triggered. left=%.2f right=%.2f front=%.2f dir=%d",
        std::isfinite(min_left_clearance) ? min_left_clearance : -1.0,
        std::isfinite(min_right_clearance) ? min_right_clearance : -1.0,
        front_path_clearance,
        doorway_escape_direction_);
      publishVelocity(cmd_vel_2d);
      return;
    }

    if (dead_end_candidate && !escape_cooldown_active) {
      clear_scene_tracking();
      start_doorway_escape(recovery_direction, front_blocked_for_door);
      RCLCPP_WARN(
        get_logger(),
        "Scene recovery: dead-end or frontal trap detected. left=%.2f right=%.2f front=%.2f dir=%d",
        std::isfinite(min_left_clearance) ? min_left_clearance : -1.0,
        std::isfinite(min_right_clearance) ? min_right_clearance : -1.0,
        front_path_clearance,
        doorway_escape_direction_);
      publishVelocity(cmd_vel_2d);
      return;
    }

    if (doorway_transit_locked) {
      arm_scene(SCENE_DOOR_TRAVERSE, doorway_transit_hold_sec_, doorway_transit_hold_sec_ + 2.0);
      const double live_heading = both_sides_visible ?
        doorway_center_heading : doorway_transit_heading_;
      doorway_transit_heading_ = normalizeAngle(
        0.85 * doorway_transit_heading_ + 0.15 * live_heading);
      const double live_lateral = both_sides_visible ?
        doorway_center_y : single_side_assist_error;
      cmd_vel_2d.twist.linear.x = doorway_transit_speed_;
      cmd_vel_2d.twist.angular.z = std::clamp(
        0.80 * doorway_transit_heading_ + 0.90 * live_lateral,
        -doorway_transit_max_angular_speed_,
        doorway_transit_max_angular_speed_);
      apply_doorway_side_guard(cmd_vel_2d, "transit_locked");
      RCLCPP_INFO_THROTTLE(
        get_logger(), *this->get_clock(), 1000,
        "Scene doorway_transit_locked: center=(%.2f, %.2f) opening=%.2f front=%.2f vx=%.2f wz=%.2f",
        std::isfinite(doorway_center_x) ? doorway_center_x : -1.0,
        std::isfinite(doorway_center_y) ? doorway_center_y : 0.0,
        std::isfinite(doorway_opening) ? doorway_opening : -1.0,
        front_path_clearance,
        cmd_vel_2d.twist.linear.x,
        cmd_vel_2d.twist.angular.z);
      publishVelocity(cmd_vel_2d);
      return;
    }

    // Must not nest under doorway_align_needed: when exit_commit_candidate is
    // true, align_needed is false (!exit_commit_candidate), so this was dead code.
    if (doorway_exit_commit_candidate) {
      arm_scene(SCENE_DOOR_TRAVERSE, 0.8, 6.0);
      cmd_vel_2d.twist.linear.x = std::clamp(
        std::max(cmd_vel_2d.twist.linear.x, 0.10), 0.10, 0.13);
      cmd_vel_2d.twist.angular.z = std::clamp(
        0.30 * path_heading_error + 0.85 * doorway_lateral_error,
        -0.08, 0.08);
      apply_doorway_side_guard(cmd_vel_2d, "exit_commit_candidate");
      RCLCPP_INFO_THROTTLE(
        get_logger(), *this->get_clock(), 1000,
        "Scene doorway_exit_commit: center=(%.2f, %.2f) opening=%.2f front=%.2f path=%.2f vx=%.2f wz=%.2f",
        std::isfinite(doorway_center_x) ? doorway_center_x : -1.0,
        std::isfinite(doorway_center_y) ? doorway_center_y : 0.0,
        std::isfinite(doorway_opening) ? doorway_opening : -1.0,
        front_path_clearance,
        path_heading_error,
        cmd_vel_2d.twist.linear.x,
        cmd_vel_2d.twist.angular.z);
      publishVelocity(cmd_vel_2d);
      return;
    }

    if (doorway_pre_align_needed && !doorway_exit_commit) {
      arm_scene(SCENE_DOOR_ALIGN, 1.2, SCENE_STUCK_TIMEOUT);
      if (scene_stuck(SCENE_STUCK_TIMEOUT) && !escape_cooldown_active) {
        if (trigger_scene_disentangle_or_escape(recovery_direction, front_blocked_for_door)) {
          return;
        }
      }
      cmd_vel_2d.twist.linear.x = 0.0;
      cmd_vel_2d.twist.angular.z = std::clamp(
        1.10 * doorway_guidance_heading + 0.95 * doorway_lateral_error,
        -0.20,
        0.20);
      if (!both_sides_visible && single_side_visible) {
        if (std::isfinite(min_left_clearance) && !std::isfinite(min_right_clearance)) {
          cmd_vel_2d.twist.angular.z = std::min(cmd_vel_2d.twist.angular.z, 0.0);
        } else if (!std::isfinite(min_left_clearance) && std::isfinite(min_right_clearance)) {
          cmd_vel_2d.twist.angular.z = std::max(cmd_vel_2d.twist.angular.z, 0.0);
        }
      }
      apply_doorway_side_guard(cmd_vel_2d, "pre_align");
      RCLCPP_INFO_THROTTLE(
        get_logger(), *this->get_clock(), 1000,
        "Scene doorway_pre_align: center=(%.2f, %.2f) opening=%.2f path=%.2f front=%.2f vx=%.2f wz=%.2f",
        std::isfinite(doorway_center_x) ? doorway_center_x : -1.0,
        std::isfinite(doorway_center_y) ? doorway_center_y : 0.0,
        std::isfinite(doorway_opening) ? doorway_opening : -1.0,
        path_heading_error,
        front_path_clearance,
        cmd_vel_2d.twist.linear.x,
        cmd_vel_2d.twist.angular.z);
      publishVelocity(cmd_vel_2d);
      return;
    }

    if (doorway_align_needed && !doorway_exit_commit) {
      arm_scene(SCENE_DOOR_ALIGN, 1.2, SCENE_STUCK_TIMEOUT);
      if (scene_stuck(SCENE_STUCK_TIMEOUT) && !escape_cooldown_active) {
        if (trigger_scene_disentangle_or_escape(recovery_direction, front_blocked_for_door)) {
          return;
        }
        RCLCPP_WARN(
          get_logger(),
          "Scene recovery: doorway align stuck, release to normal controller. left=%.2f right=%.2f opening=%.2f front=%.2f dir=%d",
          std::isfinite(min_left_clearance) ? min_left_clearance : -1.0,
          std::isfinite(min_right_clearance) ? min_right_clearance : -1.0,
          std::isfinite(doorway_opening) ? doorway_opening : -1.0,
          front_path_clearance,
          doorway_escape_direction_);
      }

      const bool allow_forward_align =
        both_sides_visible &&
        doorway_center_x > 0.32 &&
        front_path_clearance > doorway_align_min_forward_clearance_ &&
        std::abs(doorway_guidance_heading) < 0.20 &&
        std::abs(doorway_lateral_error) < 0.08 &&
        (both_sides_visible || std::abs(single_side_assist_error) < 0.04);
      cmd_vel_2d.twist.linear.x = allow_forward_align ?
        std::max(DOORWAY_ALIGN_ARC_VX, doorway_align_min_forward_speed_) : 0.0;
      cmd_vel_2d.twist.angular.z = std::clamp(
        //1.8 * doorway_guidance_heading + 1.4 * doorway_lateral_error,
	0.75 * doorway_guidance_heading + 0.90 * doorway_lateral_error,
        -DOORWAY_CENTER_ALIGN_MAX_WZ,
        DOORWAY_CENTER_ALIGN_MAX_WZ);
      apply_doorway_side_guard(cmd_vel_2d, "align");
      RCLCPP_INFO_THROTTLE(
        get_logger(), *this->get_clock(), 1000,
        "Scene doorway_align: center=(%.2f, %.2f) opening=%.2f path=%.2f front=%.2f vx=%.2f wz=%.2f",
        std::isfinite(doorway_center_x) ? doorway_center_x : -1.0,
        std::isfinite(doorway_center_y) ? doorway_center_y : 0.0,
        std::isfinite(doorway_opening) ? doorway_opening : -1.0,
        path_heading_error,
        front_path_clearance,
        cmd_vel_2d.twist.linear.x,
        cmd_vel_2d.twist.angular.z);
      publishVelocity(cmd_vel_2d);
      return;
    }

    /*#############*/
    if (doorway_exit_commit) {
      arm_scene(SCENE_DOOR_TRAVERSE, doorway_exit_commit_hold_sec_, 4.5);
      const double exit_center_wz = std::clamp(
        0.70 * doorway_lateral_error + 0.12 * std::clamp(path_heading_error, -0.8, 0.8),
	-0.08,
	0.08);
      cmd_vel_2d.twist.linear.x = std::clamp(
        std::max(cmd_vel_2d.twist.linear.x, 0.085),
	0.075,
	0.115);
      cmd_vel_2d.twist.angular.z = exit_center_wz;
      apply_doorway_side_guard(cmd_vel_2d, "exit_commit");
      RCLCPP_INFO_THROTTLE(
        get_logger(), *this->get_clock(), 1000, 
	"Scene  doorway_exit_commit: center=(%.2f, %.2f) opening=%.2f front=%.2f path=%.2f vx=%.2f wz=%.2f",
	std::isfinite(doorway_center_x) ? doorway_center_x : -1.0,
	std::isfinite(doorway_center_y) ? doorway_center_y : 0.0, 
	std::isfinite(doorway_opening) ? doorway_opening : -1.0,
	front_path_clearance,
	path_heading_error,
	cmd_vel_2d.twist.linear.x,
	cmd_vel_2d.twist.angular.z);
      publishVelocity(cmd_vel_2d);
      return;
    }    

    if (doorway_context_active && front_path_clearance > DOORWAY_CENTER_TRAVERSE_MIN_FRONT) {
      arm_scene(SCENE_DOOR_TRAVERSE, 1.4, 4.5);
      if (scene_stuck(4.5) && !escape_cooldown_active) {
        if (trigger_scene_disentangle_or_escape(recovery_direction, front_blocked_for_door)) {
          return;
        }
        RCLCPP_WARN(
          get_logger(),
          "Scene recovery: doorway traverse stuck. left=%.2f right=%.2f opening=%.2f front=%.2f dir=%d",
          std::isfinite(min_left_clearance) ? min_left_clearance : -1.0,
          std::isfinite(min_right_clearance) ? min_right_clearance : -1.0,
          std::isfinite(doorway_opening) ? doorway_opening : -1.0,
          front_path_clearance,
          doorway_escape_direction_);
        publishVelocity(cmd_vel_2d);
        return;
      }

      cmd_vel_2d.twist.linear.x = std::clamp(
        std::max(cmd_vel_2d.twist.linear.x, DOORWAY_TRAVERSE_MIN_VX),
        DOORWAY_TRAVERSE_MIN_VX,
        DOORWAY_TRAVERSE_MAX_VX);
      cmd_vel_2d.twist.angular.z = std::clamp(
        1.5 * doorway_guidance_heading + 1.8 * doorway_lateral_error,
        -DOORWAY_CENTER_TRAVERSE_MAX_WZ,
        DOORWAY_CENTER_TRAVERSE_MAX_WZ);

      // Safety guard for doorway entry:
      // if only one side is visible and that side is already very close, do not
      // keep steering toward that side (prevents side bumper rubbing door frame).
      if (!both_sides_visible && single_side_visible) {
        if (std::isfinite(min_left_clearance) && !std::isfinite(min_right_clearance) &&
          min_left_clearance < DOORWAY_SINGLE_SIDE_NEAR_FRAME_DISTANCE)
        {
          // Left frame is too close: never keep steering left.
          cmd_vel_2d.twist.angular.z = std::clamp(
            cmd_vel_2d.twist.angular.z,
            -DOORWAY_SINGLE_SIDE_NEAR_FRAME_MAX_WZ,
            0.0);
          cmd_vel_2d.twist.linear.x = std::min(
            cmd_vel_2d.twist.linear.x,
            DOORWAY_SINGLE_SIDE_NEAR_FRAME_SAFE_VX);
        } else if (!std::isfinite(min_left_clearance) && std::isfinite(min_right_clearance) &&
          min_right_clearance < DOORWAY_SINGLE_SIDE_NEAR_FRAME_DISTANCE)
        {
          // Right frame is too close: never keep steering right.
          cmd_vel_2d.twist.angular.z = std::clamp(
            cmd_vel_2d.twist.angular.z,
            0.0,
            DOORWAY_SINGLE_SIDE_NEAR_FRAME_MAX_WZ);
          cmd_vel_2d.twist.linear.x = std::min(
            cmd_vel_2d.twist.linear.x,
            DOORWAY_SINGLE_SIDE_NEAR_FRAME_SAFE_VX);
        }
      }
      apply_doorway_side_guard(cmd_vel_2d, "traverse");
      RCLCPP_INFO_THROTTLE(
        get_logger(), *this->get_clock(), 1000,
        "Scene doorway_traverse: left=%.2f right=%.2f opening=%.2f front=%.2f path=%.2f vx=%.2f wz=%.2f",
        std::isfinite(min_left_clearance) ? min_left_clearance : -1.0,
        std::isfinite(min_right_clearance) ? min_right_clearance : -1.0,
        std::isfinite(doorway_opening) ? doorway_opening : -1.0,
        front_path_clearance,
        path_heading_error,
        cmd_vel_2d.twist.linear.x,
        cmd_vel_2d.twist.angular.z);
      publishVelocity(cmd_vel_2d);
      return;
    }

    if (corridor_candidate) {
      arm_scene(SCENE_CORRIDOR, 1.0, 4.5);
      if (scene_stuck(4.5) && !escape_cooldown_active) {
        if (trigger_scene_disentangle_or_escape(recovery_direction, front_blocked_for_door)) {
          return;
        }
        RCLCPP_WARN(
          get_logger(),
          "Scene recovery: corridor follow stuck. left=%.2f right=%.2f opening=%.2f front=%.2f dir=%d",
          std::isfinite(min_left_clearance) ? min_left_clearance : -1.0,
          std::isfinite(min_right_clearance) ? min_right_clearance : -1.0,
          std::isfinite(doorway_opening) ? doorway_opening : -1.0,
          front_path_clearance,
          doorway_escape_direction_);
        publishVelocity(cmd_vel_2d);
        return;
      }

      cmd_vel_2d.twist.linear.x = std::clamp(
        std::max(cmd_vel_2d.twist.linear.x, CORRIDOR_FOLLOW_MIN_VX),
        CORRIDOR_FOLLOW_MIN_VX,
        CORRIDOR_FOLLOW_MAX_VX);
      cmd_vel_2d.twist.angular.z = std::clamp(
        1.6 * (min_left_clearance - min_right_clearance) + 0.8 * path_heading_error,
        -0.16,
        0.16);
      apply_doorway_side_guard(cmd_vel_2d, "corridor");
      RCLCPP_INFO_THROTTLE(
        get_logger(), *this->get_clock(), 1000,
        "Scene corridor_follow: left=%.2f right=%.2f opening=%.2f front=%.2f path=%.2f vx=%.2f wz=%.2f",
        std::isfinite(min_left_clearance) ? min_left_clearance : -1.0,
        std::isfinite(min_right_clearance) ? min_right_clearance : -1.0,
        doorway_opening,
        front_path_clearance,
        path_heading_error,
        cmd_vel_2d.twist.linear.x,
        cmd_vel_2d.twist.angular.z);
      publishVelocity(cmd_vel_2d);
      return;
    }

    if (wall_follow_left || wall_follow_right) {
      const bool follow_left = wall_follow_left;
      const double side_clearance = follow_left ? min_left_clearance : min_right_clearance;
      const bool wall_breakaway_heading_needed =
        std::abs(path_heading_error) > WALL_BREAKAWAY_HEADING &&
        (!both_sides_visible || side_clearance_delta > 0.12);
      const bool wall_breakaway_needed =
        side_clearance < WALL_BREAKAWAY_TIGHT_SIDE ||
        front_path_clearance < WALL_BREAKAWAY_MIN_FRONT ||
        wall_breakaway_heading_needed;

      arm_scene(
        wall_breakaway_needed ? SCENE_WALL_BREAKAWAY :
        (follow_left ? SCENE_WALL_LEFT : SCENE_WALL_RIGHT),
        0.8, 3.5);
      if (scene_stuck(3.5) && !escape_cooldown_active) {
        if (trigger_scene_disentangle_or_escape(recovery_direction, front_blocked_for_door)) {
          return;
        }
        RCLCPP_WARN(
          get_logger(),
          "Scene recovery: wall %s stuck. left=%.2f right=%.2f front=%.2f path=%.2f dir=%d",
          wall_breakaway_needed ? "breakaway" : "follow",
          std::isfinite(min_left_clearance) ? min_left_clearance : -1.0,
          std::isfinite(min_right_clearance) ? min_right_clearance : -1.0,
          front_path_clearance,
          path_heading_error,
          doorway_escape_direction_);
        publishVelocity(cmd_vel_2d);
        return;
      }

      if (wall_breakaway_needed) {
        const int breakaway_direction =
          (doorway_geometry_candidate || both_sides_visible || std::abs(path_heading_error) > 0.90) ?
          (path_heading_error >= 0.0 ? 1 : -1) :
          (follow_left ? -1 : 1);
        const double breakaway_turn = std::clamp(
          0.55 * std::abs(path_heading_error) +
          0.90 * std::max(0.0, WALL_BREAKAWAY_TIGHT_SIDE - side_clearance),
          WALL_BREAKAWAY_MIN_WZ,
          WALL_BREAKAWAY_MAX_WZ);
        cmd_vel_2d.twist.linear.x = 0.0;
        cmd_vel_2d.twist.angular.z = breakaway_direction * breakaway_turn;
        RCLCPP_INFO_THROTTLE(
          get_logger(), *this->get_clock(), 1000,
          "Scene wall_breakaway_%s: side=%.2f front=%.2f path=%.2f turn_dir=%d wz=%.2f",
          follow_left ? "left" : "right",
          side_clearance,
          front_path_clearance,
          path_heading_error,
          breakaway_direction,
          cmd_vel_2d.twist.angular.z);
        publishVelocity(cmd_vel_2d);
        return;
      }

      const double wall_error = follow_left ?
        (min_left_clearance - WALL_FOLLOW_TARGET_DISTANCE) :
        (WALL_FOLLOW_TARGET_DISTANCE - min_right_clearance);
      cmd_vel_2d.twist.linear.x = std::clamp(
        std::max(cmd_vel_2d.twist.linear.x, WALL_FOLLOW_MIN_VX),
        WALL_FOLLOW_MIN_VX,
        WALL_FOLLOW_MAX_VX);
      cmd_vel_2d.twist.angular.z = std::clamp(
        WALL_FOLLOW_GAIN * wall_error + 0.8 * path_heading_error,
        -WALL_FOLLOW_MAX_WZ,
        WALL_FOLLOW_MAX_WZ);
      RCLCPP_INFO_THROTTLE(
        get_logger(), *this->get_clock(), 1000,
        "Scene wall_follow_%s: left=%.2f right=%.2f front=%.2f path=%.2f vx=%.2f wz=%.2f",
        follow_left ? "left" : "right",
        std::isfinite(min_left_clearance) ? min_left_clearance : -1.0,
        std::isfinite(min_right_clearance) ? min_right_clearance : -1.0,
        front_path_clearance,
        path_heading_error,
        cmd_vel_2d.twist.linear.x,
        cmd_vel_2d.twist.angular.z);
      publishVelocity(cmd_vel_2d);
      return;
    }

    clear_scene_tracking();
    if (!progress_ok) {
      throw nav2_core::PlannerException("Failed to make progress");
    }
    publishVelocity(cmd_vel_2d);
    return;
  }
  RCLCPP_WARN(get_logger(), "No Scan data.");
  publishZeroVelocity();
}

void ControllerServer::updateGlobalPath()
{
  if (action_server_->is_preempt_requested()) {
    RCLCPP_DEBUG(get_logger(), "Passing new path to controller.");
    auto goal = action_server_->accept_pending_goal();
    std::string current_controller;
    if (findControllerId(goal->controller_id, current_controller)) {
      current_controller_ = current_controller;
    } else {
      RCLCPP_INFO(
        get_logger(), "Terminating action, invalid controller %s requested.",
        goal->controller_id.c_str());
      action_server_->terminate_current();
      return;
    }
    std::string current_goal_checker;
    if (findGoalCheckerId(goal->goal_checker_id, current_goal_checker)) {
      current_goal_checker_ = current_goal_checker;
    } else {
      RCLCPP_INFO(
        get_logger(), "Terminating action, invalid goal checker %s requested.",
        goal->goal_checker_id.c_str());
      action_server_->terminate_current();
      return;
    }
    setPlannerPath(goal->path);
  }
}

void ControllerServer::publishVelocity(const geometry_msgs::msg::TwistStamped & velocity)
{
  auto cmd_vel = std::make_unique<geometry_msgs::msg::Twist>(velocity.twist);
  if (vel_publisher_->is_activated() && vel_publisher_->get_subscription_count() > 0) {
    RCLCPP_DEBUG_THROTTLE(
      get_logger(), *this->get_clock(), 1000,
      "Publishing velocity: %.2f, %.2f", cmd_vel->linear.x, cmd_vel->angular.z);
    vel_publisher_->publish(std::move(cmd_vel));
  }
}

void ControllerServer::publishZeroVelocity()
{
  geometry_msgs::msg::TwistStamped velocity;
  velocity.twist.angular.x = 0;
  velocity.twist.angular.y = 0;
  velocity.twist.angular.z = 0;
  velocity.twist.linear.x = 0;
  velocity.twist.linear.y = 0;
  velocity.twist.linear.z = 0;
  velocity.header.frame_id = costmap_ros_->getBaseFrameID();
  velocity.header.stamp = now();
  publishVelocity(velocity);
}

bool ControllerServer::isGoalReached()
{
  geometry_msgs::msg::PoseStamped pose;

  if (!getRobotPose(pose)) {
    RCLCPP_ERROR(get_logger(), "Failed to get robot pose!");  // 添加错误信息
    return false;
  }

  nav_2d_msgs::msg::Twist2D twist = getThresholdedTwist(odom_sub_->getTwist());
  geometry_msgs::msg::Twist velocity = nav_2d_utils::twist2Dto3D(twist);

  // 当前位姿一直为0，目标位姿转换成相对于车当前坐标
  rclcpp::Duration tolerance(rclcpp::Duration::from_seconds(costmap_ros_->getTransformTolerance()));
  const double robot_yaw = tf2::getYaw(pose.pose.orientation);
  geometry_msgs::msg::PoseStamped transformed_end_pose;
  double dist_error = 0.0;
  double target_yaw = 0.0;
  double yaw_error = 0.0;
  auto update_goal_error = [&](const geometry_msgs::msg::PoseStamped & target_pose) {
    nav_2d_utils::transformPose(
      costmap_ros_->getTfBuffer(), costmap_ros_->getGlobalFrameID(),
      target_pose, transformed_end_pose, tolerance);
    const double dx = transformed_end_pose.pose.position.x - pose.pose.position.x;
    const double dy = transformed_end_pose.pose.position.y - pose.pose.position.y;
    dist_error = std::hypot(dx, dy);
    target_yaw = tf2::getYaw(transformed_end_pose.pose.orientation);
    yaw_error = normalizeAngle(target_yaw - robot_yaw);
  };

  // 执行到达判断
  update_goal_error(end_pose_);
  const double speed = std::hypot(velocity.linear.x, velocity.linear.y);
  const double angular_speed = std::abs(velocity.angular.z);

  if (staged_goal_mode_ && !in_final_goal_phase_) {
    geometry_msgs::msg::PoseStamped transformed_final_pose;
    nav_2d_utils::transformPose(
      costmap_ros_->getTfBuffer(), costmap_ros_->getGlobalFrameID(),
      final_goal_pose_, transformed_final_pose, tolerance);
    const double final_dx = transformed_final_pose.pose.position.x - pose.pose.position.x;
    const double final_dy = transformed_final_pose.pose.position.y - pose.pose.position.y;
    const double final_dist_error = std::hypot(final_dx, final_dy);
    const double final_target_yaw = tf2::getYaw(transformed_final_pose.pose.orientation);
    const double final_yaw_error = normalizeAngle(final_target_yaw - robot_yaw);
    // Safety: disable Stage-1 bypass to avoid false "already at final goal"
    // when goal/task state is stale or transforms are transiently inconsistent.
    // We always execute normal staged progression (stage-1 -> strict final).
    const bool allow_stage1_bypass = false;
    if (allow_stage1_bypass && final_dist_error <= final_goal_position_only_tolerance_) {
      end_pose_ = final_goal_pose_;
      in_final_goal_phase_ = true;
      setCurrentGoalCheckerTolerances(staged_phase2_xy_tolerance_, staged_phase2_yaw_tolerance_);
      goal_checkers_[current_goal_checker_]->reset();
      progress_checker_->reset();
      final_goal_xy_latch_ = false;
      final_goal_latch_start_ = now();
      transformed_end_pose = transformed_final_pose;
      dist_error = final_dist_error;
      target_yaw = final_target_yaw;
      yaw_error = final_yaw_error;
      RCLCPP_WARN(
        get_logger(),
        "Stage-1 bypassed because robot is already near final goal: final_error=%.3fm yaw=%.2fdeg speed=%.3fm/s wz=%.3frad/s",
        dist_error, yaw_error * 180.0 / M_PI, speed, angular_speed);
    }
  }


  bool reached = goal_checkers_[current_goal_checker_]->isGoalReached(
    pose.pose, transformed_end_pose.pose,
    velocity);

  // 精确补位只使用检查器自身判据，朝向由任务层收尾。
  if (current_goal_checker_ == "precise_goal_checker") {
    return reached;
  }


  if (in_final_goal_phase_ && !reached) {
    if (final_goal_yaw_managed_by_post_spin_) {
      const bool final_position_ready_for_post_spin =
        dist_error <= final_goal_strict_position_only_tolerance_ &&
        speed <= final_goal_max_speed_ &&
        angular_speed <= final_goal_max_angular_speed_;
      if (final_position_ready_for_post_spin) {
        reached = true;
        RCLCPP_INFO(
          get_logger(),
          "Final goal accepted by position-only completion (post-spin yaw mode): error=%.3fm yaw=%.2fdeg speed=%.3fm/s wz=%.3frad/s",
          dist_error, yaw_error * 180.0 / M_PI, speed, angular_speed);
      }
    }
  }

  if (in_final_goal_phase_ && !reached) {
    const bool final_pose_convergence_fallback_ok =
      dist_error <= final_goal_position_only_tolerance_ &&
      std::abs(yaw_error) <= final_goal_yaw_tolerance_ &&
      speed <= final_goal_max_speed_ &&
      angular_speed <= final_goal_max_angular_speed_;
    const bool final_position_stall_fallback_ok =
      final_goal_yaw_managed_by_post_spin_ &&
      dist_error <= final_goal_strict_position_only_tolerance_ &&
      speed <= final_goal_max_speed_ &&
      angular_speed <= final_goal_max_angular_speed_;
    const bool final_convergence_fallback_ok =
      final_pose_convergence_fallback_ok || final_position_stall_fallback_ok;
    if (final_convergence_fallback_ok) {
      if (!final_goal_xy_latch_) {
        final_goal_xy_latch_ = true;
        final_goal_latch_start_ = now();
      }
      if ((now() - final_goal_latch_start_).seconds() >= final_goal_latch_time_) {
        reached = true;
        if (final_pose_convergence_fallback_ok) {
          RCLCPP_INFO(
            get_logger(),
            "Final goal accepted by stable pose fallback: error=%.3fm yaw=%.2fdeg speed=%.3fm/s wz=%.3frad/s",
            dist_error, yaw_error * 180.0 / M_PI, speed, angular_speed);
        } else {
          RCLCPP_WARN(
            get_logger(),
            "Final goal accepted by strict position-only stall fallback: error=%.3fm yaw=%.2fdeg speed=%.3fm/s wz=%.3frad/s",
            dist_error, yaw_error * 180.0 / M_PI, speed, angular_speed);
        }
      }
    } else {
      if (dist_error <= final_goal_position_only_tolerance_) {
        RCLCPP_INFO_THROTTLE(
          get_logger(), *this->get_clock(), 2000,
          "Final goal XY is close but waiting for pose convergence: error=%.3fm yaw=%.2fdeg speed=%.3fm/s wz=%.3frad/s",
          dist_error, yaw_error * 180.0 / M_PI, speed, angular_speed);
      }
      final_goal_xy_latch_ = false;
    }
  }
 


  if (!reached) {
    return false;
  }

  // Stage-1 reached: switch to the strict final pose and continue control loop.
  if (staged_goal_mode_ && !in_final_goal_phase_) {
    end_pose_ = final_goal_pose_;
    in_final_goal_phase_ = true;
    setCurrentGoalCheckerTolerances(staged_phase2_xy_tolerance_, staged_phase2_yaw_tolerance_);
    goal_checkers_[current_goal_checker_]->reset();
    progress_checker_->reset();

    final_goal_xy_latch_ = false;
    final_goal_latch_start_ = now();

    RCLCPP_INFO(
      get_logger(),
      "Stage-1 goal reached, switching to final strict goal (%.2f, %.2f).",
      end_pose_.pose.position.x, end_pose_.pose.position.y);
    return false;
  }

  RCLCPP_INFO(
    get_logger(),
    "Robot: (%.3f, %.3f, %.3f), Target: (%.3f, %.3f, %.3f), Error: %.3fm, %.3fdeg",
    pose.pose.position.x, pose.pose.position.y, robot_yaw,
    transformed_end_pose.pose.position.x, transformed_end_pose.pose.position.y, target_yaw,
    dist_error, yaw_error * 180.0 / M_PI);

  return true;
}

bool ControllerServer::getRobotPose(geometry_msgs::msg::PoseStamped & pose)
{
  geometry_msgs::msg::PoseStamped current_pose;
  if (!costmap_ros_->getRobotPose(current_pose)) {
    return false;
  }
  pose = current_pose;
  return true;
}

void ControllerServer::speedLimitCallback(const nav2_msgs::msg::SpeedLimit::SharedPtr msg)
{
  ControllerMap::iterator it;
  for (it = controllers_.begin(); it != controllers_.end(); ++it) {
    it->second->setSpeedLimit(msg->speed_limit, msg->percentage);
  }
}

rcl_interfaces::msg::SetParametersResult
ControllerServer::dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  std::lock_guard<std::mutex> lock(dynamic_params_lock_);

  for (auto parameter : parameters) {
    const auto & type = parameter.get_type();
    const auto & name = parameter.get_name();

    // If we are trying to change the parameter of a plugin we can just skip it at this point
    // as they handle parameter changes themselves and don't need to lock the mutex
    if (name.find('.') != std::string::npos) {
      continue;
    }

    if (type == ParameterType::PARAMETER_DOUBLE) {
      if (name == "controller_frequency") {
        controller_frequency_ = parameter.as_double();
      } else if (name == "min_x_velocity_threshold") {
        min_x_velocity_threshold_ = parameter.as_double();
      } else if (name == "min_y_velocity_threshold") {
        min_y_velocity_threshold_ = parameter.as_double();
      } else if (name == "min_theta_velocity_threshold") {
        min_theta_velocity_threshold_ = parameter.as_double();
      } else if (name == "failure_tolerance") {
        failure_tolerance_ = parameter.as_double();
      } else if (name == "staged_goal_distance") {
        staged_goal_distance_ = parameter.as_double();
      } else if (name == "staged_goal_min_path_length") {
        staged_goal_min_path_length_ = parameter.as_double();
      } else if (name == "staged_phase1_xy_tolerance") {
        staged_phase1_xy_tolerance_ = parameter.as_double();
      } else if (name == "staged_phase1_yaw_tolerance") {
        staged_phase1_yaw_tolerance_ = parameter.as_double();
      } else if (name == "staged_phase2_xy_tolerance") {
        staged_phase2_xy_tolerance_ = parameter.as_double();
      } else if (name == "staged_phase2_yaw_tolerance") {
        staged_phase2_yaw_tolerance_ = parameter.as_double();
      } else if (name == "final_goal_position_only_tolerance") {
        final_goal_position_only_tolerance_ = parameter.as_double();
      } else if (name == "final_goal_strict_position_only_tolerance") {
        final_goal_strict_position_only_tolerance_ = parameter.as_double();
      } else if (name == "final_goal_yaw_tolerance") {
        final_goal_yaw_tolerance_ = parameter.as_double();
      } else if (name == "final_goal_latch_time") {
        final_goal_latch_time_ = parameter.as_double();
      } else if (name == "final_goal_max_speed") {
        final_goal_max_speed_ = parameter.as_double();
      } else if (name == "final_goal_max_angular_speed") {
        final_goal_max_angular_speed_ = parameter.as_double();
      } else if (name == "final_goal_yaw_managed_by_post_spin") {
        final_goal_yaw_managed_by_post_spin_ = parameter.as_bool();
      } else if (name == "front_stop_base_distance") {
        front_stop_base_distance_ = parameter.as_double();
      } else if (name == "front_stop_speed_gain") {
        front_stop_speed_gain_ = parameter.as_double();
      } else if (name == "front_emergency_stop_distance") {
        front_emergency_stop_distance_ = parameter.as_double();
      } else if (name == "front_emergency_stop_lateral_margin") {
        front_emergency_stop_lateral_margin_ = parameter.as_double();
      } else if (name == "doorway_side_frame_y_margin") {
        doorway_side_frame_y_margin_ = parameter.as_double();
      } else if (name == "laser_offset_x") {
        laser_offset_x_ = parameter.as_double();
      } else if (name == "laser_offset_y") {
        laser_offset_y_ = parameter.as_double();
      } else if (name == "laser_yaw") {
        laser_yaw_ = parameter.as_double();
      } else if (name == "laser_flip_y") {
        laser_flip_y_ = parameter.as_bool();
      } else if (name == "doorway_align_min_forward_speed") {
        doorway_align_min_forward_speed_ = parameter.as_double();
      } else if (name == "doorway_align_min_forward_clearance") {
        doorway_align_min_forward_clearance_ = parameter.as_double();
      } else if (name == "doorway_exit_commit_hold_sec") {
        doorway_exit_commit_hold_sec_ = parameter.as_double();
      } else if (name == "doorway_transit_min_opening") {
        doorway_transit_min_opening_ = parameter.as_double();
      } else if (name == "doorway_transit_min_front_clearance") {
        doorway_transit_min_front_clearance_ = parameter.as_double();
      } else if (name == "doorway_transit_speed") {
        doorway_transit_speed_ = parameter.as_double();
      } else if (name == "doorway_transit_max_angular_speed") {
        doorway_transit_max_angular_speed_ = parameter.as_double();
      } else if (name == "doorway_transit_hold_sec") {
        doorway_transit_hold_sec_ = parameter.as_double();
      }
    } else if (type == ParameterType::PARAMETER_BOOL) {
      if (name == "staged_goal_mode") {
        staged_goal_mode_ = parameter.as_bool();
      } else if (name == "generic_realtime_avoidance_only") {
        generic_realtime_avoidance_only_ = parameter.as_bool();
      } else if (name == "front_emergency_stop_enabled") {
        front_emergency_stop_enabled_ = parameter.as_bool();
      }
    }
  }

  result.successful = true;
  return result;
}

}  // namespace nav2_controller

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(nav2_controller::ControllerServer)
