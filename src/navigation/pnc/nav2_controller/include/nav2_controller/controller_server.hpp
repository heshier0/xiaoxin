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

#ifndef NAV2_CONTROLLER__CONTROLLER_SERVER_HPP_
#define NAV2_CONTROLLER__CONTROLLER_SERVER_HPP_

#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>
#include <mutex>

#include "nav2_core/controller.hpp"
#include "nav2_core/progress_checker.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "tf2_ros/transform_listener.h"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/msg/speed_limit.hpp"
#include "nav_2d_utils/odom_subscriber.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_util/simple_action_server.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_loader.hpp"
#include "pluginlib/class_list_macros.hpp"

#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"
#include "std_msgs/msg/string.hpp"

namespace nav2_controller
{

class ProgressChecker;
/**
 * @class nav2_controller::ControllerServer
 * @brief This class hosts variety of plugins of different algorithms to
 * complete control tasks from the exposed FollowPath action server.
 */
class ControllerServer : public nav2_util::LifecycleNode
{
public:
  using ControllerMap = std::unordered_map<std::string, nav2_core::Controller::Ptr>;
  using GoalCheckerMap = std::unordered_map<std::string, nav2_core::GoalChecker::Ptr>;

  /**
   * @brief Constructor for nav2_controller::ControllerServer
   * @param options Additional options to control creation of the node.
   */
  explicit ControllerServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  /**
   * @brief Destructor for nav2_controller::ControllerServer
   */
  ~ControllerServer();

protected:
  /**
   * @brief Configures controller parameters and member variables
   *
   * Configures controller plugin and costmap; Initialize odom subscriber,
   * velocity publisher and follow path action server.
   * @param state LifeCycle Node's state
   * @return Success or Failure
   * @throw pluginlib::PluginlibException When failed to initialize controller
   * plugin
   */
  nav2_util::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override;
  /**
   * @brief Activates member variables
   *
   * Activates controller, costmap, velocity publisher and follow path action
   * server
   * @param state LifeCycle Node's state
   * @return Success or Failure
   */
  nav2_util::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override;
  /**
   * @brief Deactivates member variables
   *
   * Deactivates follow path action server, controller, costmap and velocity
   * publisher. Before calling deactivate state, velocity is being set to zero.
   * @param state LifeCycle Node's state
   * @return Success or Failure
   */
  nav2_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override;
  /**
   * @brief Calls clean up states and resets member variables.
   *
   * Controller and costmap clean up state is called, and resets rest of the
   * variables
   * @param state LifeCycle Node's state
   * @return Success or Failure
   */
  nav2_util::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override;
  /**
   * @brief Called when in Shutdown state
   * @param state LifeCycle Node's state
   * @return Success or Failure
   */
  nav2_util::CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state) override;

  using Action = nav2_msgs::action::FollowPath;
  using ActionServer = nav2_util::SimpleActionServer<Action>;

  // Our action server implements the FollowPath action
  std::unique_ptr<ActionServer> action_server_;

  /**
   * @brief FollowPath action server callback. Handles action server updates and
   * spins server until goal is reached
   *
   * Provides global path to controller received from action client. Twist
   * velocities for the robot are calculated and published using controller at
   * the specified rate till the goal is reached.
   * @throw nav2_core::PlannerException
   */
  void computeControl();

  /**
   * @brief Find the valid controller ID name for the given request
   *
   * @param c_name The requested controller name
   * @param name Reference to the name to use for control if any valid available
   * @return bool Whether it found a valid controller to use
   */
  bool findControllerId(const std::string & c_name, std::string & name);

  /**
   * @brief Find the valid goal checker ID name for the specified parameter
   *
   * @param c_name The goal checker name
   * @param name Reference to the name to use for goal checking if any valid available
   * @return bool Whether it found a valid goal checker to use
   */
  bool findGoalCheckerId(const std::string & c_name, std::string & name);

  /**
   * @brief Assigns path to controller
   * @param path Path received from action server
   */
  void setPlannerPath(const nav_msgs::msg::Path & path);
  /**
   * @brief Calculates velocity and publishes to "cmd_vel" topic
   */
  void computeAndPublishVelocity();
  /**
   * @brief Calls setPlannerPath method with an updated path received from
   * action server
   */
  void updateGlobalPath();
  /**
   * @brief Calls velocity publisher to publish the velocity on "cmd_vel" topic
   * @param velocity Twist velocity to be published
   */
  void publishVelocity(const geometry_msgs::msg::TwistStamped & velocity);
  /**
   * @brief Callback for laser scan data
   * @param scan Laser scan data
   */
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan);

  /**
   * @brief Callback for ultrasonic data
   * @param msg Ultrasonic data
   */
  void ultrasonicCallback(const std_msgs::msg::Int16MultiArray::SharedPtr msg);

  /**
   * @brief Calls velocity publisher to publish zero velocity
   */
  void publishZeroVelocity();
  /**
   * @brief Checks if goal is reached
   * @return true or false
   */
  bool isGoalReached();
  /**
   * @brief Obtain current pose of the robot
   * @param pose To store current pose of the robot
   * @return true if able to obtain current pose of the robot, else false
   */
  bool getRobotPose(geometry_msgs::msg::PoseStamped & pose);

  /**
   * @brief Compute a staging goal pose by retreating from final goal along path.
   * @param path Current global path
   * @param staging_pose Output staging goal pose
   * @return true if a valid staging goal pose is found
   */
  bool computeStagingGoalPose(
    const nav_msgs::msg::Path & path,
    geometry_msgs::msg::PoseStamped & staging_pose);

  /**
   * @brief Update active goal checker tolerances for staged goal mode.
   * @param xy_tolerance XY goal tolerance
   * @param yaw_tolerance yaw goal tolerance
   */
  void setCurrentGoalCheckerTolerances(double xy_tolerance, double yaw_tolerance);

  /**
   * @brief Tell the path controller when the scan-validated doorway transit owns motion.
   * @param active True while crossing an observed passable doorway centerline.
   */
  void setDoorwayTransitCollisionAllowance(bool active);

  /**
   * @brief get the thresholded velocity
   * @param velocity The current velocity from odometry
   * @param threshold The minimum velocity to return non-zero
   * @return double velocity value
   */
  double getThresholdedVelocity(double velocity, double threshold)
  {
    return (std::abs(velocity) > threshold) ? velocity : 0.0;
  }

  /**
   * @brief get the thresholded Twist
   * @param Twist The current Twist from odometry
   * @return Twist Twist after thresholds applied
   */
  nav_2d_msgs::msg::Twist2D getThresholdedTwist(const nav_2d_msgs::msg::Twist2D & twist)
  {
    nav_2d_msgs::msg::Twist2D twist_thresh;
    twist_thresh.x = getThresholdedVelocity(twist.x, min_x_velocity_threshold_);
    twist_thresh.y = getThresholdedVelocity(twist.y, min_y_velocity_threshold_);
    twist_thresh.theta = getThresholdedVelocity(twist.theta, min_theta_velocity_threshold_);
    return twist_thresh;
  }

  /**
   * @brief Callback executed when a parameter change is detected
   * @param event ParameterEvent message
   */
  rcl_interfaces::msg::SetParametersResult
  dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters);

  // Dynamic parameters handler
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr dyn_params_handler_;
  std::mutex dynamic_params_lock_;

  // The controller needs a costmap node
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::unique_ptr<nav2_util::NodeThread> costmap_thread_;

  // Publishers and subscribers
  std::unique_ptr<nav_2d_utils::OdomSubscriber> odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  std::mutex scan_mutex_;
  sensor_msgs::msg::LaserScan::SharedPtr latest_scan_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::Twist>::SharedPtr vel_publisher_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr data_health_publisher_;
  rclcpp::TimerBase::SharedPtr data_health_timer_;
  bool waiting_for_navigation_data_{false};
  rclcpp::Subscription<nav2_msgs::msg::SpeedLimit>::SharedPtr speed_limit_sub_;
  rclcpp::Subscription<std_msgs::msg::Int16MultiArray>::SharedPtr ultrasonic_sub_;
  std_msgs::msg::Int16MultiArray::SharedPtr latest_ultrasonic_;
  std::mutex ultrasonic_mutex_;

  // Progress Checker Plugin
  pluginlib::ClassLoader<nav2_core::ProgressChecker> progress_checker_loader_;
  nav2_core::ProgressChecker::Ptr progress_checker_;
  std::string default_progress_checker_id_;
  std::string default_progress_checker_type_;
  std::string progress_checker_id_;
  std::string progress_checker_type_;

  // Goal Checker Plugin
  pluginlib::ClassLoader<nav2_core::GoalChecker> goal_checker_loader_;
  GoalCheckerMap goal_checkers_;
  std::vector<std::string> default_goal_checker_ids_;
  std::vector<std::string> default_goal_checker_types_;
  std::vector<std::string> goal_checker_ids_;
  std::vector<std::string> goal_checker_types_;
  std::string goal_checker_ids_concat_, current_goal_checker_;

  // Controller Plugins
  pluginlib::ClassLoader<nav2_core::Controller> lp_loader_;
  ControllerMap controllers_;
  std::vector<std::string> default_ids_;
  std::vector<std::string> default_types_;
  std::vector<std::string> controller_ids_;
  std::vector<std::string> controller_types_;
  std::string controller_ids_concat_, current_controller_;

  double controller_frequency_;
  double min_x_velocity_threshold_;
  double min_y_velocity_threshold_;
  double min_theta_velocity_threshold_;

  double failure_tolerance_;
  bool publish_zero_velocity_;

  // Whether we've published the single controller warning yet
  geometry_msgs::msg::PoseStamped end_pose_;
  geometry_msgs::msg::PoseStamped final_goal_pose_;
  bool following_path_goal_locked_{false};
  bool staged_goal_mode_{true};
  bool in_final_goal_phase_{true};
  double staged_goal_distance_{0.45};
  double staged_goal_min_path_length_{0.80};
  double staged_phase1_xy_tolerance_{0.18};
  double staged_phase1_yaw_tolerance_{0.35};
  double staged_phase2_xy_tolerance_{0.05};
  double staged_phase2_yaw_tolerance_{0.02};

  double final_goal_position_only_tolerance_{0.16};
  double final_goal_strict_position_only_tolerance_{0.08};
  double final_goal_yaw_tolerance_{0.35};
  double final_goal_latch_time_{0.6};
  double final_goal_max_speed_{0.04};
  double final_goal_max_angular_speed_{0.08};
  bool final_goal_yaw_managed_by_post_spin_{true};
  bool final_goal_xy_latch_{false};
  rclcpp::Time final_goal_latch_start_;
  double front_stop_base_distance_{0.31};
  double front_stop_speed_gain_{0.55};
  bool front_emergency_stop_enabled_{true};
  double front_emergency_stop_distance_{0.18};
  double front_emergency_stop_lateral_margin_{0.20};
  double doorway_side_frame_y_margin_{0.08};
  double laser_offset_x_{0.29374};
  double laser_offset_y_{-0.003};
  double laser_yaw_{0.0};
  bool laser_flip_y_{true};
  double doorway_align_min_forward_speed_{0.05};
  double doorway_align_min_forward_clearance_{0.43};
  double doorway_exit_commit_hold_sec_{1.4};
  double doorway_transit_min_opening_{0.72};
  double doorway_transit_min_front_clearance_{0.43};
  double doorway_transit_speed_{0.09};
  double doorway_transit_max_angular_speed_{0.07};
  double doorway_transit_hold_sec_{2.5};
  bool generic_realtime_avoidance_only_{true};


  // Last time the controller generated a valid command
  rclcpp::Time last_valid_cmd_time_;

  // Doorway escape state: back away first, then rotate away from the close side.
  int doorway_escape_phase_{0};
  int doorway_escape_direction_{0};
  rclcpp::Time doorway_escape_until_;
  rclcpp::Time doorway_escape_cooldown_until_;
  bool doorway_centerline_mode_active_{false};
  double doorway_centerline_heading_{0.0};
  rclcpp::Time doorway_centerline_until_;
  bool doorway_transit_active_{false};
  double doorway_transit_heading_{0.0};
  rclcpp::Time doorway_transit_until_;
  bool doorway_collision_allowance_active_{false};
  int scene_mode_{0};
  rclcpp::Time scene_mode_until_;
  rclcpp::Time scene_progress_deadline_;
  geometry_msgs::msg::PoseStamped scene_progress_pose_;
  bool scene_progress_pose_valid_{false};

  // Current path container
  nav_msgs::msg::Path current_path_;

private:
  /**
    * @brief Callback for speed limiting messages
    * @param msg Shared pointer to nav2_msgs::msg::SpeedLimit
    */
  void speedLimitCallback(const nav2_msgs::msg::SpeedLimit::SharedPtr msg);
};

}  // namespace nav2_controller

#endif  // NAV2_CONTROLLER__CONTROLLER_SERVER_HPP_
