#include "moveit_follow_joint_server.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <thread>

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kPalmMinRad = 1.57;
constexpr double kPalmMaxRad = -1.57;
constexpr uint16_t kPalmMinRaw = 700;
constexpr uint16_t kPalmMaxRaw = 1500;
constexpr double kRotateWristMinRad = -1.57;
constexpr double kRotateWristMaxRad = 1.57;
constexpr int16_t kRotateWristMinRaw = 500;
constexpr int16_t kRotateWristMaxRaw = 3500;
constexpr uint16_t kHandCommandSpeed = 2000;

int rad_to_deg(double rad) {
    return static_cast<int>(std::lround(rad * kRadToDeg));
}

int16_t palm_rad_to_raw(double rad) {
    const double clamped = std::clamp(rad, kPalmMinRad, kPalmMaxRad);
    const double ratio = (clamped - kPalmMinRad) / (kPalmMaxRad - kPalmMinRad);
    const double raw = static_cast<double>(kPalmMinRaw) +
                       ratio * static_cast<double>(kPalmMaxRaw - kPalmMinRaw);
    return static_cast<int16_t>(std::lround(raw));
}

int16_t rotate_wrist_rad_to_raw(double rad) {
    const double clamped = std::clamp(rad, kRotateWristMinRad, kRotateWristMaxRad);
    const double ratio = (clamped - kRotateWristMinRad) / (kRotateWristMaxRad - kRotateWristMinRad);
    const double raw = static_cast<double>(kRotateWristMinRaw) +
                       ratio * static_cast<double>(kRotateWristMaxRaw - kRotateWristMinRaw);
    return static_cast<int16_t>(std::lround(raw));
}
}  // namespace

MoveItFollowJointServer::MoveItFollowJointServer(rclcpp::Node& node,
                                                 std::shared_ptr<unit::RobotArm> arm,
                                                 std::shared_ptr<unit::RobotHand> hand,
                                                 int arm_side,
                                                 std::vector<std::string> arm_joint_names,
                                                 std::string rotate_wrist_joint_name,
                                                 UpdateWristCacheCallback update_wrist_cache_cb)
    : node_(node),
      arm_(std::move(arm)),
      hand_(std::move(hand)),
      arm_side_(arm_side),
      arm_joint_names_(std::move(arm_joint_names)),
      rotate_wrist_joint_name_(std::move(rotate_wrist_joint_name)),
      all_joint_names_(arm_joint_names_),
      update_wrist_cache_cb_(std::move(update_wrist_cache_cb)) {
    all_joint_names_.push_back(rotate_wrist_joint_name_);
}

void MoveItFollowJointServer::start(const std::string& action_name) {
    server_ = rclcpp_action::create_server<FollowJT>(
        node_.get_node_base_interface(),
        node_.get_node_clock_interface(),
        node_.get_node_logging_interface(),
        node_.get_node_waitables_interface(),
        action_name,
        std::bind(&MoveItFollowJointServer::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
        std::bind(&MoveItFollowJointServer::handle_cancel, this, std::placeholders::_1),
        std::bind(&MoveItFollowJointServer::handle_accepted, this, std::placeholders::_1));

    RCLCPP_INFO(node_.get_logger(),
                "MoveIt FollowJointTrajectory server ready on '%s'",
                action_name.c_str());
}

rclcpp_action::GoalResponse MoveItFollowJointServer::handle_goal(
    const rclcpp_action::GoalUUID&,
    std::shared_ptr<const FollowJT::Goal> goal) {
    if (!arm_ || !hand_) {
        RCLCPP_WARN(node_.get_logger(), "Rejecting trajectory goal: robot interfaces not ready");
        return rclcpp_action::GoalResponse::REJECT;
    }
    if (goal->trajectory.points.empty()) {
        RCLCPP_WARN(node_.get_logger(), "Rejecting trajectory goal: empty trajectory");
        return rclcpp_action::GoalResponse::REJECT;
    }
    if (goal->trajectory.joint_names.size() != all_joint_names_.size()) {
        RCLCPP_WARN(node_.get_logger(),
                    "Rejecting trajectory goal: joint count mismatch (%zu vs %zu)",
                    goal->trajectory.joint_names.size(),
                    all_joint_names_.size());
        return rclcpp_action::GoalResponse::REJECT;
    }
    for (const auto& joint_name : all_joint_names_) {
        if (std::find(goal->trajectory.joint_names.begin(),
                      goal->trajectory.joint_names.end(),
                      joint_name) == goal->trajectory.joint_names.end()) {
            RCLCPP_WARN(node_.get_logger(),
                        "Rejecting trajectory goal: missing joint '%s'",
                        joint_name.c_str());
            return rclcpp_action::GoalResponse::REJECT;
        }
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse MoveItFollowJointServer::handle_cancel(
    const std::shared_ptr<GoalHandle> goal_handle) {
    (void)goal_handle;
    return rclcpp_action::CancelResponse::ACCEPT;
}

void MoveItFollowJointServer::handle_accepted(const std::shared_ptr<GoalHandle> goal_handle) {
    std::thread(&MoveItFollowJointServer::execute, this, goal_handle).detach();
}

void MoveItFollowJointServer::execute(const std::shared_ptr<GoalHandle> goal_handle) {
    const auto goal = goal_handle->get_goal();
    const auto& trajectory = goal->trajectory;
    const auto start_time = std::chrono::steady_clock::now();
    
    // 打印调试信息
    RCLCPP_INFO(node_.get_logger(), "MoveItFollowJointServer::execute started, arm_side=%d (LEFT=%d, RIGHT=%d)", 
                arm_side_, unit::LEFT_ARM, unit::RIGHT_ARM);
    std::string joint_names_str;
    for (size_t i = 0; i < trajectory.joint_names.size(); ++i) {
        if (i > 0) joint_names_str += ", ";
        joint_names_str += trajectory.joint_names[i];
    }
    RCLCPP_INFO(node_.get_logger(), "Trajectory joint_names: [%s]", joint_names_str.c_str());

    for (size_t point_index = 0; rclcpp::ok() && point_index < trajectory.points.size(); ++point_index) {
        if (goal_handle->is_canceling()) {
            auto result = std::make_shared<FollowJT::Result>();
            result->error_code = control_msgs::action::FollowJointTrajectory_Result::SUCCESSFUL;
            result->error_string = "canceled";
            goal_handle->canceled(result);
            return;
        }

        const auto& point = trajectory.points[point_index];
        auto command = build_joint_command(point, trajectory.joint_names);
        if (!command) {
            auto result = std::make_shared<FollowJT::Result>();
            result->error_code = control_msgs::action::FollowJointTrajectory_Result::INVALID_GOAL;
            result->error_string = "invalid joint command";
            goal_handle->abort(result);
            return;
        }

        const auto target_ns = rclcpp::Duration(point.time_from_start).nanoseconds();
        std::this_thread::sleep_until(start_time + std::chrono::nanoseconds(target_ns));
        arm_->set_angles(arm_side_, command->arm_angles);
        
        // 更新手腕旋转缓存（暂时代替单片机反馈，确保MoveIt收到正确的joint_state）
        if (update_wrist_cache_cb_) {
            update_wrist_cache_cb_(hand_side(), command->rotate_wrist_target);
            RCLCPP_INFO(node_.get_logger(), 
                        "Updated rotate_wrist cache for %s: raw=%d",
                        (arm_side_ == unit::LEFT_ARM) ? "left" : "right",
                        command->rotate_wrist_target);
        }
        
        if (!send_rotate_wrist_target(command->rotate_wrist_target)) {
            auto result = std::make_shared<FollowJT::Result>();
            result->error_code = control_msgs::action::FollowJointTrajectory_Result::INVALID_JOINTS;
            result->error_string = "hand rotate wrist state unavailable";
            goal_handle->abort(result);
            return;
        }
        
        // if (!send_palm_target(command->palm_target)) {
        //     auto result = std::make_shared<FollowJT::Result>();
        //     result->error_code = control_msgs::action::FollowJointTrajectory_Result::INVALID_JOINTS;
        //     result->error_string = "hand palm state unavailable";
        //     goal_handle->abort(result);
        //     return;
        // }

        auto feedback = std::make_shared<FollowJT::Feedback>();
        feedback->joint_names = all_joint_names_;
        feedback->desired = point;
        feedback->actual = point;
        feedback->error = trajectory_msgs::msg::JointTrajectoryPoint();
        goal_handle->publish_feedback(feedback);
    }

    auto result = std::make_shared<FollowJT::Result>();
    result->error_code = control_msgs::action::FollowJointTrajectory_Result::SUCCESSFUL;
    result->error_string = "ok";
    goal_handle->succeed(result);
}

std::optional<MoveItFollowJointServer::JointCommand> MoveItFollowJointServer::build_joint_command(
    const trajectory_msgs::msg::JointTrajectoryPoint& point,
    const std::vector<std::string>& goal_joint_names) const {
    if (point.positions.size() != goal_joint_names.size()) {
        return std::nullopt;
    }

    JointCommand command;
    command.arm_angles.resize(unit::ARM_JOINTS_COUNT, 0);

    for (size_t i = 0; i < arm_joint_names_.size(); ++i) {
        const auto it = std::find(goal_joint_names.begin(), goal_joint_names.end(), arm_joint_names_[i]);
        if (it == goal_joint_names.end()) {
            return std::nullopt;
        }
        const size_t source_index = static_cast<size_t>(std::distance(goal_joint_names.begin(), it));
        command.arm_angles[i] = rad_to_deg(point.positions.at(source_index));
    }
    
    // 打印 point.positions 和 goal_joint_names
    std::string positions_str;
    for (size_t i = 0; i < point.positions.size(); ++i) {
        if (i > 0) positions_str += ", ";
        positions_str += goal_joint_names[i] + "=" + std::to_string(point.positions[i]);
    }
    RCLCPP_INFO(node_.get_logger(), "build_joint_command: input positions = [%s] (rad)", positions_str.c_str());

    const auto rotate_wrist_it = std::find(goal_joint_names.begin(), goal_joint_names.end(), rotate_wrist_joint_name_);
    if (rotate_wrist_it == goal_joint_names.end()) {
        return std::nullopt;
    }
    const size_t rotate_wrist_index = static_cast<size_t>(std::distance(goal_joint_names.begin(), rotate_wrist_it));
    const double rotate_wrist_rad = point.positions.at(rotate_wrist_index);
    command.rotate_wrist_target = rotate_wrist_rad_to_raw(rotate_wrist_rad);
    
    RCLCPP_INFO(node_.get_logger(), 
                "rotate_wrist: joint_name=%s, rad=%.4f, raw=%d",
                rotate_wrist_joint_name_.c_str(),
                rotate_wrist_rad,
                command.rotate_wrist_target);

    // 打印 arm_angles 的值
    std::string angles_str;
    for (size_t i = 0; i < command.arm_angles.size(); ++i) {
        if (i > 0) angles_str += ", ";
        angles_str += std::to_string(command.arm_angles[i]);
    }
    RCLCPP_INFO(node_.get_logger(), "build_joint_command: arm_angles = [%s] (degrees), rotate_wrist_target = %d (raw)", angles_str.c_str(), command.rotate_wrist_target);

    // const auto palm_it = std::find(goal_joint_names.begin(), goal_joint_names.end(), palm_joint_name_);
    // if (palm_it == goal_joint_names.end()) {
    //     return std::nullopt;
    // }
    // const size_t palm_index = static_cast<size_t>(std::distance(goal_joint_names.begin(), palm_it));
    // command.palm_target = palm_rad_to_raw(point.positions.at(palm_index));
    return command;
}

bool MoveItFollowJointServer::send_palm_target(int16_t palm_target) const {
    std::array<uint16_t, unit::HAND_JOINTS_COUNT> cached_positions{};
    if (!hand_->get_cached_positions(hand_side(), cached_positions)) {
        return false;
    }

    std::vector<uint16_t> positions(cached_positions.begin(), cached_positions.end());
    std::vector<uint16_t> speeds(unit::HAND_JOINTS_COUNT, kHandCommandSpeed);
    // 将 int16_t 转换为 uint16_t（保持位模式不变）
    positions[unit::RobotHand::PALM] = static_cast<uint16_t>(palm_target);
    hand_->set_joint_targets(hand_side(), positions, speeds);
    return true;
}

bool MoveItFollowJointServer::send_rotate_wrist_target(int16_t rotate_wrist_target) const {
    // std::array<uint16_t, unit::HAND_JOINTS_COUNT> cached_positions{};
    // if (!hand_->get_cached_positions(hand_side(), cached_positions)) {
    //     RCLCPP_WARN(node_.get_logger(), "hand get cached positions failed.");
    //     return false;
    // }

    // std::vector<uint16_t> positions(cached_positions.begin(), cached_positions.end());
    // 使用固定的手掌位置，不使用缓存（避免单片机反馈错误影响）
    std::vector<uint16_t> positions;
    if (hand_side() == unit::LEFT_HAND) {
        // 左手固定位置：700 700 700 700 700 1100 2000 2000 500
        positions = {700, 700, 700, 700, 700, 1100, 2000, 2000, 500};
    } else {
        // 右手固定位置：3400 700 700 3400 3400 1100 2000 2000 500
        positions = {3400, 700, 700, 3400, 3400, 1100, 2000, 2000, 500};
    }
    
    std::vector<uint16_t> speeds(unit::HAND_JOINTS_COUNT, kHandCommandSpeed);
    // 将 int16_t 转换为 uint16_t（保持位模式不变）
    positions[unit::RobotHand::ROTATE_WRIST] = static_cast<uint16_t>(rotate_wrist_target);
    
    RCLCPP_INFO(node_.get_logger(), 
                "send_rotate_wrist_target for %s: fixed positions with rotate_wrist=%d",
                (hand_side() == unit::LEFT_HAND) ? "left" : "right",
                rotate_wrist_target);
    
    hand_->set_joint_targets(hand_side(), positions, speeds);
    return true;
}

int MoveItFollowJointServer::hand_side() const {
    return (arm_side_ == unit::LEFT_ARM) ? unit::LEFT_HAND : unit::RIGHT_HAND;
}
