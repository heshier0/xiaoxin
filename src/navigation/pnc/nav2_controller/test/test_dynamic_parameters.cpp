// Copyright (c) 2021, Samsung Research America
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
// limitations under the License. Reserved.

#include <math.h>

#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "nav2_util/lifecycle_node.hpp"
#include "nav2_controller/controller_server.hpp"
#include "rclcpp/rclcpp.hpp"

class ControllerShim : public nav2_controller::ControllerServer
{
public:
  ControllerShim()
  : nav2_controller::ControllerServer(rclcpp::NodeOptions())
  {
  }

  // Since we cannot call configure/activate due to costmaps
  // requiring TF
  void setDynamicCallback()
  {
    auto node = shared_from_this();
    // Add callback for dynamic parameters
    dyn_params_handler_ = node->add_on_set_parameters_callback(
      std::bind(&ControllerShim::dynamicParamsShim, this, std::placeholders::_1));
  }

  nav2_core::GoalChecker::Ptr preparePreciseChecker()
  {
    declare_parameter("precise_goal_checker.xy_goal_tolerance", 0.05);
    current_goal_checker_ = "precise_goal_checker";
    auto checker = goal_checker_loader_.createSharedInstance("nav2_controller::PositionGoalChecker");
    checker->initialize(shared_from_this(), current_goal_checker_, nullptr);
    goal_checkers_[current_goal_checker_] = checker;
    return checker;
  }

  void applyOrdinaryTolerances()
  {
    setCurrentGoalCheckerTolerances(0.16, 0.22);
  }

  void updateOrdinaryPath()
  {
    declare_parameter("position_goal_checker.xy_goal_tolerance", 0.14);
    declare_parameter("position_goal_checker.yaw_goal_tolerance", 3.14);
    current_goal_checker_ = "position_goal_checker";
    auto checker = goal_checker_loader_.createSharedInstance("nav2_controller::SimpleGoalChecker");
    checker->initialize(shared_from_this(), current_goal_checker_, nullptr);
    goal_checkers_[current_goal_checker_] = checker;
    current_controller_ = "FollowPath";
    controllers_[current_controller_] = lp_loader_.createSharedInstance(
      "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController");
    staged_goal_mode_ = false;
    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    path.poses.resize(2);
    path.poses.back().pose.position.x = 1.0;
    setPlannerPath(path);
  }

  rcl_interfaces::msg::SetParametersResult
  dynamicParamsShim(std::vector<rclcpp::Parameter> parameters)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;
    dynamicParametersCallback(parameters);
    return result;
  }
};

class RclCppFixture
{
public:
  RclCppFixture() {rclcpp::init(0, nullptr);}
  ~RclCppFixture() {rclcpp::shutdown();}
};
RclCppFixture g_rclcppfixture;

TEST(WPTest, precise_checker_preserves_tolerance_when_path_is_updated)
{
  auto controller = std::make_shared<ControllerShim>();
  auto checker = controller->preparePreciseChecker();
  controller->applyOrdinaryTolerances();
  EXPECT_DOUBLE_EQ(controller->get_parameter("precise_goal_checker.xy_goal_tolerance").as_double(), 0.05);
  geometry_msgs::msg::Pose pose;
  geometry_msgs::msg::Pose goal;
  geometry_msgs::msg::Twist velocity;
  pose.orientation.w = 1.0;
  goal.orientation.w = 1.0;
  // 复现现场 15.6 厘米误差：普通到达容差不能覆盖精确补位判据。
  goal.position.x = 0.156;
  EXPECT_FALSE(checker->isGoalReached(pose, goal, velocity));
  goal.position.x = 0.04;
  goal.orientation.w = 0.0;
  goal.orientation.z = 1.0;
  EXPECT_TRUE(checker->isGoalReached(pose, goal, velocity));
}

TEST(WPTest, ordinary_path_does_not_replace_14cm_with_stage_tolerance)
{
  auto controller = std::make_shared<ControllerShim>();
  controller->updateOrdinaryPath();
  EXPECT_DOUBLE_EQ(controller->get_parameter("position_goal_checker.xy_goal_tolerance").as_double(), 0.14);
  EXPECT_DOUBLE_EQ(controller->get_parameter("position_goal_checker.yaw_goal_tolerance").as_double(), 3.14);
}

TEST(WPTest, test_dynamic_parameters)
{
  auto controller = std::make_shared<ControllerShim>();
  controller->setDynamicCallback();

  auto rec_param = std::make_shared<rclcpp::AsyncParametersClient>(
    controller->get_node_base_interface(), controller->get_node_topics_interface(),
    controller->get_node_graph_interface(),
    controller->get_node_services_interface());

  auto results = rec_param->set_parameters_atomically(
    {rclcpp::Parameter("controller_frequency", 100.0),
      rclcpp::Parameter("min_x_velocity_threshold", 100.0),
      rclcpp::Parameter("min_y_velocity_threshold", 100.0),
      rclcpp::Parameter("min_theta_velocity_threshold", 100.0),
      rclcpp::Parameter("failure_tolerance", 5.0)});

  rclcpp::spin_until_future_complete(
    controller->get_node_base_interface(),
    results);

  EXPECT_EQ(controller->get_parameter("controller_frequency").as_double(), 100.0);
  EXPECT_EQ(controller->get_parameter("min_x_velocity_threshold").as_double(), 100.0);
  EXPECT_EQ(controller->get_parameter("min_y_velocity_threshold").as_double(), 100.0);
  EXPECT_EQ(controller->get_parameter("min_theta_velocity_threshold").as_double(), 100.0);
  EXPECT_EQ(controller->get_parameter("failure_tolerance").as_double(), 5.0);
}
