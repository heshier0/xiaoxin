#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>
#include "robot_control_node/action/arm_action.hpp"
#include "robot_unit.hpp"


class ArmActionServer {
public:
    using ArmAction = robot_control_node::action::ArmAction;
    using GoalHandleArmAction = rclcpp_action::ServerGoalHandle<ArmAction>;

    ArmActionServer(rclcpp::Node& node, std::shared_ptr<unit::RobotArm> arm,
                    std::shared_ptr<unit::RobotHand> hand);
    ~ArmActionServer();
   
    void start();
private:
    rclcpp::Node& node_;
    std::shared_ptr<unit::RobotArm> arm_;
    std::shared_ptr<unit::RobotHand> hand_;
    rclcpp_action::Server<ArmAction>::SharedPtr action_server_;

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_feedback_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_result_pub_;
    std::atomic<uint64_t> cmd_seq_{0};
    std::mutex cmd_thread_mutex_;
    std::mutex cmd_wait_mutex_;
    std::condition_variable cmd_cv_;
    std::thread cmd_thread_;

    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID& uuid,
        std::shared_ptr<const ArmAction::Goal> goal);

    rclcpp_action::CancelResponse handle_cancel(
        const std::shared_ptr<GoalHandleArmAction> goal_handle);

    void handle_accepted(const std::shared_ptr<GoalHandleArmAction> goal_handle);
    
    void execute(const std::shared_ptr<GoalHandleArmAction> goal_handle);

    void setup_cmd_topics();
    void on_cmd(const std_msgs::msg::String::SharedPtr msg);
    void stop_cmd();
    bool wait_or_preempted(std::chrono::duration<double> duration, uint64_t seq);
    bool set_rotate_wrist(int arm_side, uint16_t rotate_wrist);
    void execute_cmd_wave(int arm_side, std::array<int, 4> angles,
                          bool has_rotate_wrist, uint16_t rotate_wrist,
                          uint8_t cycles, float period_sec, uint64_t seq);
    void publish_cmd_result(bool success, uint64_t seq, const std::string& message);
};
