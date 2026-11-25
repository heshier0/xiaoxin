#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <sys/un.h>
#include <thread>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/vector3.hpp"
#include "moveit_follow_joint_server.hpp"
#include "mcu_upgrade.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_control_node/msg/arm_side_state.hpp"
#include "robot_control_node/msg/foot_side_state.hpp"
#include "robot_control_node/msg/hand_side_state.hpp"
#include "robot_control_node/msg/head_state.hpp"
#include "robot_control_node/msg/joint_state.hpp"
#include "robot_unit.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "udp_transport.hpp"

class ThreadPool;
class HandActionServer;
class ArmActionServer;

namespace unix_socket {
class UnixSocketServer;
}

class RobotNode : public rclcpp::Node {
public:
    RobotNode();
    ~RobotNode();
    
    // 更新手腕旋转关节缓存（用于 MoveIt 反馈，暂时代替单片机反馈）
    void update_rotate_wrist_cache(int hand_side, int16_t raw_target);

private:
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr head_pos_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr upgrade_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr chest_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mcu_restart_sub_;

    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr real_vel_pub_;
    rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
    rclcpp::Publisher<robot_control_node::msg::HandSideState>::SharedPtr left_hand_state_pub_;
    rclcpp::Publisher<robot_control_node::msg::HandSideState>::SharedPtr right_hand_state_pub_;
    rclcpp::Publisher<robot_control_node::msg::ArmSideState>::SharedPtr left_arm_state_pub_;
    rclcpp::Publisher<robot_control_node::msg::ArmSideState>::SharedPtr right_arm_state_pub_;
    rclcpp::Publisher<robot_control_node::msg::FootSideState>::SharedPtr foot_state_pub_;
    rclcpp::Publisher<robot_control_node::msg::HeadState>::SharedPtr head_state_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr alarm_pub_;
    rclcpp::Publisher<std_msgs::msg::Int16MultiArray>::SharedPtr ultrasonic_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr bed_wetting_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr shutdown_info_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr boot_info_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr upgrade_status_pub_;
    
    // 订阅 planner 发送的目标关节值（用于替代单片机反馈）
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr planner_target_sub_;

    rclcpp::TimerBase::SharedPtr battery_timer_;
    rclcpp::TimerBase::SharedPtr hand_state_timer_;
    rclcpp::TimerBase::SharedPtr hand_joint_state_timer_;
    rclcpp::TimerBase::SharedPtr arm_state_timer_;
    rclcpp::TimerBase::SharedPtr arm_joint_state_timer_;
    rclcpp::TimerBase::SharedPtr head_state_timer_;
    rclcpp::TimerBase::SharedPtr foot_state_timer_;
    rclcpp::TimerBase::SharedPtr joint_state_timer_;
    rclcpp::TimerBase::SharedPtr joint_state_diagnostic_timer_;
    rclcpp::TimerBase::SharedPtr emergency_recovery_timer_;
    rclcpp::TimerBase::SharedPtr upgrade_timeout_timer_;

    rclcpp::CallbackGroup::SharedPtr base_command_callback_group_;
    rclcpp::CallbackGroup::SharedPtr head_command_callback_group_;
    rclcpp::CallbackGroup::SharedPtr system_command_callback_group_;
    rclcpp::CallbackGroup::SharedPtr battery_query_callback_group_;
    rclcpp::CallbackGroup::SharedPtr arm_joint_query_callback_group_;
    rclcpp::CallbackGroup::SharedPtr arm_state_query_callback_group_;
    rclcpp::CallbackGroup::SharedPtr hand_joint_query_callback_group_;
    rclcpp::CallbackGroup::SharedPtr hand_state_query_callback_group_;
    rclcpp::CallbackGroup::SharedPtr head_state_query_callback_group_;
    rclcpp::CallbackGroup::SharedPtr foot_state_query_callback_group_;
    rclcpp::CallbackGroup::SharedPtr diagnostics_callback_group_;
    rclcpp::CallbackGroup::SharedPtr emergency_recovery_callback_group_;

    std::unique_ptr<ArmActionServer> arm_action_srv_;
    std::unique_ptr<HandActionServer> hand_action_srv_;
    std::unique_ptr<MoveItFollowJointServer> left_follow_server_;
    std::unique_ptr<MoveItFollowJointServer> right_follow_server_;

    std::unique_ptr<unix_socket::UnixSocketServer> unix_socket_srv_;
    std::shared_ptr<udp::UdpTransport> udp_;
    std::shared_ptr<unit::RobotArm> arm_;
    std::shared_ptr<unit::RobotHand> hand_;
    std::unique_ptr<unit::RobotFoot> foot_;
    int16_t foot_error_codes_[2] = {0, 0};
    bool foot_error_codes_seen_ = false;
    std::unique_ptr<unit::RobotHead> head_;
    std::unique_ptr<unit::RobotChest> chest_;
    std::unique_ptr<unit::RobotBattery> battery_;
    std::unique_ptr<unit::RobotAlarmInfo> alarm_;

    std::mutex head_state_mutex_;
    int head_current_h_{0};
    int head_current_v_{0};
    bool head_current_h_valid_{false};
    bool head_current_v_valid_{false};
    int head_total_h_{0};
    int head_total_v_{0};
    bool head_total_h_valid_{false};
    bool head_total_v_valid_{false};

    std::string local_ip_;
    uint16_t local_port_;
    std::string remote_ip_;
    uint16_t remote_port_;

    // STM32 开关机上报共用落盘路径（真机须配持久目录，/tmp 掉电即失）
    std::string power_log_path_;
    std::string upgrade_server_host_;
    uint16_t upgrade_http_port_{4333};
    double upgrade_http_timeout_sec_{120.0};
    std::mutex upgrade_mutex_;
    mcu_upgrade::Target upgrade_target_{};
    std::string upgrade_request_id_;
    std::string upgrade_file_name_;
    uint16_t upgrade_checksum_{0};
    uint32_t upgrade_file_size_{0};
    uint8_t upgrade_http_progress_{255};
    int64_t upgrade_http_deadline_ns_{0};
    bool upgrade_http_complete_{false};
    std::unordered_map<uint16_t, uint8_t> upgrade_device_progress_;
    std::unordered_set<uint16_t> upgrade_completed_devices_;
    bool upgrade_command_acknowledged_{false};
    bool upgrade_active_{false};

    std::vector<std::string> left_hand_joint_names_;
    std::vector<std::string> right_hand_joint_names_;

    std::vector<std::string> left_arm_joint_names_;
    std::vector<std::string> right_arm_joint_names_;
    std::string left_palm_joint_name_;
    std::string right_palm_joint_name_;
    std::string left_rotate_wrist_joint_name_;
    std::string right_rotate_wrist_joint_name_;

    std::mutex joint_state_cache_mutex_;
    std::array<std::optional<double>, 4> left_arm_pos_cache_;
    std::array<std::optional<double>, 4> right_arm_pos_cache_;
    std::optional<double> left_palm_pos_cache_;
    std::optional<double> right_palm_pos_cache_;
    std::optional<double> left_rotate_wrist_pos_cache_;
    std::optional<double> right_rotate_wrist_pos_cache_;
    // 标志位：是否使用目标值代替单片机反馈（用于 MoveIt 规划时）
    std::atomic<bool> left_use_target_for_rotate_wrist_{false};
    std::atomic<bool> right_use_target_for_rotate_wrist_{false};
    std::optional<double> left_rotate_wrist_target_cache_;
    std::optional<double> right_rotate_wrist_target_cache_;

    double foot_update_rate_hz_{50.0};
    double cmd_timeout_sec_{2.0};
    double cmd_send_epsilon_{1e-4};

    std::atomic<bool> udp_processing_{true};
    std::thread udp_process_thread_;
    std::atomic<bool> emergency_pressed_{false};
    std::atomic<bool> emergency_stop_button_pressed_{false};
    std::atomic<bool> emergency_recovery_pending_{false};
    std::atomic<bool> emergency_recovery_running_{false};
    std::atomic<int64_t> emergency_recovery_deadline_ns_{0};
    std::atomic<uint64_t> arm_position_query_count_{0};
    std::atomic<uint64_t> hand_position_query_count_{0};
    std::atomic<uint64_t> arm_feedback_count_{0};
    std::atomic<uint64_t> hand_feedback_count_{0};
    std::atomic<uint64_t> joint_state_publish_count_{0};
    std::atomic<int64_t> last_arm_query_time_ns_{0};
    std::atomic<int64_t> last_hand_query_time_ns_{0};
    std::atomic<int64_t> last_arm_feedback_time_ns_{0};
    std::atomic<int64_t> last_hand_feedback_time_ns_{0};
    std::atomic<int64_t> last_joint_state_publish_time_ns_{0};
    std::atomic<int64_t> last_joint_state_ros_stamp_ns_{0};

    double ticks_to_rad(int32_t ticks) const;
    double palm_raw_to_rad(uint16_t raw) const;
    double rotate_wrist_raw_to_rad(int16_t raw) const;

    void record_joint_state_publish(const char* source, const sensor_msgs::msg::JointState& msg);
    void publish_combined_joint_state();

    // 线程池
    std::unique_ptr<ThreadPool> thread_pool_;

private:
    // 数据接收处理线程
    void on_unix_socket_data(const std::vector<uint8_t>& data, const sockaddr_un& client_addr);
    void on_udp_packet(const std::vector<uint8_t>& packet);

    void set_cmd_vel_cb(const geometry_msgs::msg::Twist::SharedPtr msg);
    void set_head_pos_cb(const geometry_msgs::msg::Vector3::SharedPtr msg);
    void upgrade_cb(const std_msgs::msg::String::SharedPtr msg);
    void send_upgrade_command_();
    void handle_upgrade_ack_();
    void handle_upgrade_progress_(const mcu_upgrade::Progress& progress);
    void on_upgrade_timeout_();
    void publish_upgrade_status_(const std::string& state, const std::string& step,
                                 const mcu_upgrade::Progress* progress = nullptr,
                                 bool finished = false);
    void chest_cmd_cb(const std_msgs::msg::String::SharedPtr msg);
    void mcu_restart_cb(const std_msgs::msg::String::SharedPtr msg);
    void planner_target_cb(const sensor_msgs::msg::JointState::SharedPtr msg);

    // STM32 开关机上报均为一次性推送，共用日志文件，topic 分开。
    void handle_shutdown_report_(const std::vector<int16_t>& raw_value);
    void handle_boot_report_(const std::vector<int16_t>& raw_value);
    void append_power_log_(const std::string& tag, const std::string& text);
    void log_last_power_records_();

    void on_battery_timer();
    void on_hand_state_timer();
    void on_arm_state_timer();
    void on_head_state_timer();
    void on_foot_state_timer();
    void log_foot_wheel_faults_(const robot_control_node::msg::FootSideState& msg);
    void on_joint_state_timer();
    void on_joint_state_diagnostic_timer();
    void schedule_emergency_recovery();
    void on_emergency_recovery_timer();

    // 启用/禁用所有模块的状态自动上报
    void enable_all_state_reporting(bool enable);
};
