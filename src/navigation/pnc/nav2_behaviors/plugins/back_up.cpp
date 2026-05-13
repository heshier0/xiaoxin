// Copyright (c) 2022 Joshua Wallace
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

#include "nav2_behaviors/plugins/back_up.hpp"

namespace nav2_behaviors
{

Status BackUp::onRun(const std::shared_ptr<const BackUpAction::Goal> command)
{
  if (command->target.y != 0.0 || command->target.z != 0.0) {
    RCLCPP_INFO(
      logger_,
      "Backing up in Y and Z not supported, will only move in X.");
    return Status::FAILED;
  }

  // Silently ensure that both the speed and direction are negative.
  command_x_ = -std::fabs(command->target.x);
  command_speed_ = -std::fabs(command->speed);
  command_time_allowance_ = command->time_allowance;

  end_time_ = this->clock_->now() + command_time_allowance_;

  if (!nav2_util::getCurrentPose(
      initial_pose_, *tf_, global_frame_, robot_base_frame_,
      transform_tolerance_))
  {
    RCLCPP_ERROR(logger_, "Initial robot pose is not available.");
    return Status::FAILED;
  }

  return Status::SUCCEEDED;
}

void BackUp::onConfigure()
{
  DriveOnHeading<nav2_msgs::action::BackUp>::onConfigure();

  auto node = node_.lock();
  ultrasonic_sub_ = node->create_subscription<std_msgs::msg::Int16MultiArray>(
    "/ultrasonic_ranges",
    rclcpp::SystemDefaultsQoS(),
    std::bind(&BackUp::ultrasonicCallback, this, std::placeholders::_1));
}

Status BackUp::onCycleUpdate()
{
  {
    std::lock_guard<std::mutex> lock(ultrasonic_mutex_);
    if (latest_ultrasonic_ != nullptr && latest_ultrasonic_->data.size() >= 4) {
      // Check rear sensors (indices 1, 2, 3 -> IDs 2, 3, 4)
      int r1 = latest_ultrasonic_->data[1];
      int r2 = latest_ultrasonic_->data[2];
      int r3 = latest_ultrasonic_->data[3];
      const int REAR_STOP_DISTANCE = 250; // mm
      if ((1 < r1 && r1 < REAR_STOP_DISTANCE) || 
          (1 < r2 && r2 < REAR_STOP_DISTANCE) ||
          (1 < r3 && r3 < REAR_STOP_DISTANCE)) {
        RCLCPP_WARN(
          logger_,
          "Rear obstacle too close! (Ultrasonic: %d, %d, %d mm). Stopping.", r1, r2, r3);
        this->stopRobot();
        return Status::FAILED;
      }
    }
  }

  return DriveOnHeading<nav2_msgs::action::BackUp>::onCycleUpdate();
}

void BackUp::ultrasonicCallback(const std_msgs::msg::Int16MultiArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(ultrasonic_mutex_);
  latest_ultrasonic_ = msg;
}

}  // namespace nav2_behaviors

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_behaviors::BackUp, nav2_core::Behavior)
