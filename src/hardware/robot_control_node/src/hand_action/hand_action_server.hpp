#pragma once

#include <atomic>
#include <chrono>
#include <mutex>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>

#include "robot_control_node/action/hand_action.hpp"
#include "hand_motion_queue.hpp"

#include "robot_unit.hpp"

class HandActionServer {
public:
    using HandAction = robot_control_node::action::HandAction;
    using GoalHandle = rclcpp_action::ServerGoalHandle<HandAction>;
    
    HandActionServer(rclcpp::Node& node, std::shared_ptr<unit::RobotHand> hand);
    ~HandActionServer();

    void start(); //启动action server  + 两个队列

    //把on_modbus_read汇总的状态发布成JointState
    void setup_joint_state_publishers();
private:
    rclcpp::Node& node_;
    std::shared_ptr<unit::RobotHand> hand_;
    hand_motion::HandMotionQueue left_q_;
    hand_motion::HandMotionQueue right_q_;

    rclcpp_action::Server<HandAction>::SharedPtr server_;

    // rosbridge-friendly topic API (std_msgs/String with JSON payloads)
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr cmd_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_feedback_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_result_pub_;
    rclcpp::TimerBase::SharedPtr cmd_timer_;
    std::mutex cmd_mutex_;
    uint64_t cmd_seq_{0};
    bool cmd_active_{false};
    std::chrono::steady_clock::time_point cmd_start_{};
    std::chrono::milliseconds cmd_timeout_{0};
    HandAction::Goal cmd_goal_{};

    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr left_js_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr right_js_pub_;
    std::vector<std::string> left_names_;
    std::vector<std::string> right_names_;
    mutable std::mutex last_pose_mutex_;
    std::optional<hand_motion::HandPose> left_last_pose_;
    std::optional<hand_motion::HandPose> right_last_pose_;

    //action callbacks
    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID&,
        std::shared_ptr<const HandAction::Goal> goal);
    
    rclcpp_action::CancelResponse handle_cancel(
        const std::shared_ptr<GoalHandle> goal_handle);

    void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle);
    
    bool build_motion_from_goal(const HandAction::Goal& goal,
                                hand_motion::Motion& out_motion,
                                std::string& err);

    void setup_cmd_topics();
    void on_cmd(const std_msgs::msg::String::SharedPtr msg);
    void on_cmd_timer();
    std::chrono::milliseconds estimate_timeout(const HandAction::Goal& goal) const;
    
    // helpers: preset motion
    hand_motion::HandPose sanitize_pose(int hand_side, const hand_motion::HandPose& in, uint16_t default_speed) const;
    hand_motion::HandPose make_current_pose(int hand_side, const hand_motion::HandPose& fallback, uint16_t speed) const;
    std::optional<hand_motion::HandPose>& last_pose_for(int hand_side);
    const std::optional<hand_motion::HandPose>& last_pose_for(int hand_side) const;
    hand_motion::HandPose make_open_pose(int hand_side, uint16_t speed) const;
    hand_motion::HandPose make_fist_pose(int hand_side, uint16_t speed) const;
    hand_motion::HandPose make_ok_pose(int hand_side, uint16_t speed) const;
    //queue select
    hand_motion::HandMotionQueue& queue_for(int hand_side);

    //send pos
    void output_pose(int hand_side, const hand_motion::HandPose& pose);

    //publish joint states (from RobotHand state callback)
    void on_hand_state(int hand_side, const unit::RobotHand::HandState& st);
};
