#include "arm_action_server.hpp"
#include <thread>
#include <chrono>
#include <algorithm>

ArmActionServer::ArmActionServer(rclcpp::Node& node, std::shared_ptr<unit::RobotArm> arm)
    : node_(node), arm_(std::move(arm))
{
}

void ArmActionServer::start()
{
    action_server_ = rclcpp_action::create_server<ArmAction>(
        node_.get_node_base_interface(),
        node_.get_node_clock_interface(),
        node_.get_node_logging_interface(),
        node_.get_node_waitables_interface(),
        "arm_action",
        std::bind(&ArmActionServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&ArmActionServer::handle_cancel, this, std::placeholders::_1),
        std::bind(&ArmActionServer::handle_accepted, this, std::placeholders::_1));
}

rclcpp_action::GoalResponse ArmActionServer::handle_goal(
    const rclcpp_action::GoalUUID& uuid,
    std::shared_ptr<const ArmAction::Goal> goal)
{
    (void)uuid;
    if (!arm_) {
        RCLCPP_WARN(node_.get_logger(), "ArmActionServer: received goal but arm is not initialized");
        return rclcpp_action::GoalResponse::REJECT;
    }
    if (goal->arm_side != unit::LEFT_ARM && goal->arm_side != unit::RIGHT_ARM) {
        RCLCPP_WARN(node_.get_logger(), "ArmActionServer: received goal with invalid arm_side: %d", goal->arm_side);
        return rclcpp_action::GoalResponse::REJECT;
    }
    if (goal->cycles == 0 || goal->period_sec <= 0.0f) {
        RCLCPP_WARN(node_.get_logger(), "ArmActionServer: cycles or period invalid");
        return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse ArmActionServer::handle_cancel(
    const std::shared_ptr<GoalHandleArmAction> goal_handle)
{
    (void)goal_handle;
    RCLCPP_INFO(node_.get_logger(), "ArmActionServer: received request to cancel goal");
    return rclcpp_action::CancelResponse::ACCEPT;
}

void ArmActionServer::handle_accepted(const std::shared_ptr<GoalHandleArmAction> goal_handle)
{
    std::thread{&ArmActionServer::execute, this, goal_handle}.detach();
}

void ArmActionServer::execute(const std::shared_ptr<GoalHandleArmAction> goal_handle)
{
    RCLCPP_INFO(node_.get_logger(), "ArmActionServer: executing goal");
    const auto goal = goal_handle->get_goal();
    const uint8_t cycles = goal->cycles;
    const float period_sec = goal->period_sec;
    const int arm_side = goal->arm_side;
    const int pitch = goal->lift_angle;
    const int yaw = goal->extend_angle;
    const int roll = goal->roll_angle;
    const int elbow_bend = goal->elbow_angle;

    ArmAction::Feedback feedback;
    const auto sleep_half = std::chrono::duration<double>(period_sec * 0.5f);

    //raise arm: shoulder pitch/yaw + elbow bend, roll neutral
    std::vector<int> pose = {0, 0, 0, 0};
    pose[0] = pitch;
    pose[1] = yaw;
    pose[2] = roll;
    pose[3] = 0;
    arm_->set_angles(arm_side, pose);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    for (uint8_t i = 0; rclcpp::ok() && i < cycles; ++i) {
        if (goal_handle->is_canceling()) {
            auto result = std::make_shared<ArmAction::Result>();
            result->success = false;
            result->message = "canceled";
            goal_handle->canceled(result);
            return;
        }

        //extend arm
        pose[3] = elbow_bend;
        arm_->set_angles(arm_side, pose);
        std::this_thread::sleep_for(sleep_half);

        //retract arm
        pose[3] = 0;
        arm_->set_angles(arm_side, pose);
        std::this_thread::sleep_for(sleep_half);

        //publish feedback
        feedback.progress = float(i + 1) / float(cycles);
        feedback.cycle_index = i + 1;
        feedback.cycle_total = cycles;
        goal_handle->publish_feedback(std::make_shared<ArmAction::Feedback>(feedback));
    }
    //put down
    pose = {0, 0, 0, 0};
    arm_->set_angles(arm_side, pose);

    auto result = std::make_shared<ArmAction::Result>();
    result->success = true;
    result->message = "ok";
    goal_handle->succeed(result);
}