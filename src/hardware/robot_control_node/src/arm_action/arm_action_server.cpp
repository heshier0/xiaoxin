#include "arm_action_server.hpp"
#include "arm_topic_command.hpp"
#include "nlohmann/json.hpp"
#include <thread>
#include <chrono>
#include <algorithm>

namespace {
constexpr uint16_t kHandCommandSpeed = 3000;

bool current_hand_positions(
    const std::shared_ptr<unit::RobotHand>& hand,
    int hand_side,
    std::vector<uint16_t>& positions)
{
    std::array<uint16_t, unit::HAND_JOINTS_COUNT> cached_positions{};
    if (!hand || !hand->get_cached_positions(hand_side, cached_positions)) {
        return false;
    }
    positions.assign(cached_positions.begin(), cached_positions.end());
    return true;
}
}

ArmActionServer::ArmActionServer(rclcpp::Node& node, std::shared_ptr<unit::RobotArm> arm,
                                 std::shared_ptr<unit::RobotHand> hand)
    : node_(node), arm_(std::move(arm)), hand_(std::move(hand))
{
}

ArmActionServer::~ArmActionServer()
{
    stop_cmd();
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
    setup_cmd_topics();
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
    const std::array<int, 4> angles = {
        goal->lift_angle, goal->extend_angle, goal->roll_angle, goal->elbow_angle};
    std::string error;
    if (!validate_arm_angles(goal->arm_side, angles, error)) {
        RCLCPP_WARN(node_.get_logger(), "ArmActionServer: %s", error.c_str());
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

void ArmActionServer::setup_cmd_topics()
{
    cmd_feedback_pub_ = node_.create_publisher<std_msgs::msg::String>(
        "arm_action_cmd/feedback", 10);
    cmd_result_pub_ = node_.create_publisher<std_msgs::msg::String>(
        "arm_action_cmd/result", 10);
    cmd_sub_ = node_.create_subscription<std_msgs::msg::String>(
        "arm_action_cmd/goal", 10,
        std::bind(&ArmActionServer::on_cmd, this, std::placeholders::_1));
}

void ArmActionServer::stop_cmd()
{
    ++cmd_seq_;
    cmd_cv_.notify_all();
    std::lock_guard<std::mutex> lock(cmd_thread_mutex_);
    if (cmd_thread_.joinable()) cmd_thread_.join();
}

bool ArmActionServer::wait_or_preempted(
    std::chrono::duration<double> duration, uint64_t seq)
{
    std::unique_lock<std::mutex> lock(cmd_wait_mutex_);
    return cmd_cv_.wait_for(lock, duration, [this, seq] {
        return cmd_seq_.load() != seq || !rclcpp::ok();
    });
}

void ArmActionServer::publish_cmd_result(
    bool success, uint64_t seq, const std::string& message)
{
    nlohmann::json result;
    result["success"] = success;
    result["seq"] = seq;
    result["message"] = message;
    std_msgs::msg::String msg;
    msg.data = result.dump();
    cmd_result_pub_->publish(msg);
}

void ArmActionServer::on_cmd(const std_msgs::msg::String::SharedPtr msg)
{
    ArmTopicCommand command;
    std::string error;
    if (!parse_arm_topic_command(msg->data, command, error)) {
        publish_cmd_result(false, cmd_seq_.load(), error);
        return;
    }

    stop_cmd();
    const uint64_t seq = cmd_seq_.load();
    if (command.mode == ArmCommandMode::CANCEL) {
        publish_cmd_result(true, seq, "canceled");
        return;
    }
    if (command.mode == ArmCommandMode::POSE) {
        if (command.has_rotate_wrist) {
            if (!set_rotate_wrist(command.arm_side, command.rotate_wrist)) {
                publish_cmd_result(false, seq, "hand state unavailable, refusing to overwrite finger pose");
                return;
            }
        }
        arm_->set_angles(command.arm_side,
                         std::vector<int>(command.angles.begin(), command.angles.end()));
        publish_cmd_result(true, seq, "ok");
        return;
    }

    std::lock_guard<std::mutex> lock(cmd_thread_mutex_);
    cmd_thread_ = std::thread(
        &ArmActionServer::execute_cmd_wave, this, command.arm_side,
        command.angles, command.has_rotate_wrist, command.rotate_wrist,
        command.cycles, command.period_sec, seq);
}

bool ArmActionServer::set_rotate_wrist(int arm_side, uint16_t rotate_wrist)
{
    if (!hand_) return false;
    const int hand_side = (arm_side == unit::LEFT_ARM) ? unit::LEFT_HAND : unit::RIGHT_HAND;
    std::vector<uint16_t> positions;
    if (!current_hand_positions(hand_, hand_side, positions)) {
        RCLCPP_WARN(node_.get_logger(),
                    "rotate_wrist skipped for %s: hand state unavailable, refusing to overwrite finger pose",
                    (hand_side == unit::LEFT_HAND) ? "left" : "right");
        return false;
    }
    positions[unit::RobotHand::ROTATE_WRIST] = rotate_wrist;
    hand_->set_joint_targets(
        hand_side, positions, std::vector<uint16_t>(unit::HAND_JOINTS_COUNT, kHandCommandSpeed));
    return true;
}

void ArmActionServer::execute_cmd_wave(
    int arm_side, std::array<int, 4> angles,
    bool has_rotate_wrist, uint16_t rotate_wrist,
    uint8_t cycles, float period_sec, uint64_t seq)
{
    if (has_rotate_wrist) {
        if (!set_rotate_wrist(arm_side, rotate_wrist)) {
            publish_cmd_result(false, seq, "hand state unavailable, refusing to overwrite finger pose");
            return;
        }
    }
    std::vector<int> pose = {angles[0], angles[1], angles[2], 0};
    arm_->set_angles(arm_side, pose);
    if (wait_or_preempted(std::chrono::milliseconds(200), seq)) return;

    const auto half_period = std::chrono::duration<double>(period_sec * 0.5);
    for (uint8_t i = 0; i < cycles; ++i) {
        pose[3] = angles[3];
        arm_->set_angles(arm_side, pose);
        if (wait_or_preempted(half_period, seq)) return;

        pose[3] = 0;
        arm_->set_angles(arm_side, pose);
        if (wait_or_preempted(half_period, seq)) return;

        nlohmann::json feedback;
        feedback["seq"] = seq;
        feedback["arm_side"] = arm_side;
        feedback["mode"] = "wave";
        feedback["progress"] = float(i + 1) / float(cycles);
        feedback["cycle_index"] = i + 1;
        feedback["cycle_total"] = cycles;
        std_msgs::msg::String msg;
        msg.data = feedback.dump();
        cmd_feedback_pub_->publish(msg);
    }

    arm_->set_angles(arm_side, {0, 0, 0, 0});
    publish_cmd_result(true, seq, "ok");
}
