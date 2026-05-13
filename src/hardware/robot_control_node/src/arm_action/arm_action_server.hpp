#pragma once

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include "robot_control_node/action/arm_action.hpp"
#include "robot_unit.hpp"


class ArmActionServer {
public:
    using ArmAction = robot_control_node::action::ArmAction;
    using GoalHandleArmAction = rclcpp_action::ServerGoalHandle<ArmAction>;

    ArmActionServer(rclcpp::Node& node, std::shared_ptr<unit::RobotArm> arm);
   
    void start();
private:
    rclcpp::Node& node_;
    std::shared_ptr<unit::RobotArm> arm_;
    rclcpp_action::Server<ArmAction>::SharedPtr action_server_;

    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID& uuid,
        std::shared_ptr<const ArmAction::Goal> goal);

    rclcpp_action::CancelResponse handle_cancel(
        const std::shared_ptr<GoalHandleArmAction> goal_handle);

    void handle_accepted(const std::shared_ptr<GoalHandleArmAction> goal_handle);
    
    void execute(const std::shared_ptr<GoalHandleArmAction> goal_handle);
};