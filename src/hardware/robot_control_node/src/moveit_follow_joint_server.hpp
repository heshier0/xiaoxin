#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

#include "robot_unit/common.hpp"
#include "robot_unit/robot_arm.hpp"
#include "robot_unit/robot_hand.hpp"

class MoveItFollowJointServer {
public:
    using FollowJT = control_msgs::action::FollowJointTrajectory;
    using GoalHandle = rclcpp_action::ServerGoalHandle<FollowJT>;
    using UpdateWristCacheCallback = std::function<void(int hand_side, int16_t raw_target)>;

    MoveItFollowJointServer(rclcpp::Node& node,
                            std::shared_ptr<unit::RobotArm> arm,
                            std::shared_ptr<unit::RobotHand> hand,
                            int arm_side,
                            std::vector<std::string> arm_joint_names,
                            std::string rotate_wrist_joint_name,
                            UpdateWristCacheCallback update_wrist_cache_cb = nullptr);

    void start(const std::string& action_name);

private:
    struct JointCommand {
        std::vector<int> arm_angles;
        int16_t rotate_wrist_target{0};
        int16_t palm_target{0};
    };

    rclcpp::Node& node_;
    std::shared_ptr<unit::RobotArm> arm_;
    std::shared_ptr<unit::RobotHand> hand_;
    int arm_side_;
    std::vector<std::string> arm_joint_names_;
    std::string rotate_wrist_joint_name_;
    std::string palm_joint_name_;
    std::vector<std::string> all_joint_names_;
    rclcpp_action::Server<FollowJT>::SharedPtr server_;
    UpdateWristCacheCallback update_wrist_cache_cb_;

    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID&,
        std::shared_ptr<const FollowJT::Goal> goal);

    rclcpp_action::CancelResponse handle_cancel(
        const std::shared_ptr<GoalHandle> goal_handle);

    void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle);
    void execute(const std::shared_ptr<GoalHandle> goal_handle);

    std::optional<JointCommand> build_joint_command(
        const trajectory_msgs::msg::JointTrajectoryPoint& point,
        const std::vector<std::string>& goal_joint_names) const;
    bool send_palm_target(int16_t palm_target) const;
    bool send_rotate_wrist_target(int16_t rotate_wrist_target) const;
    int hand_side() const;
};
