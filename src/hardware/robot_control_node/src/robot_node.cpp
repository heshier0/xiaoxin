#include "robot_node.hpp"
#include "hand_action/hand_action_server.hpp"
#include "arm_action/arm_action_server.hpp"


#include "modbus_reg.h"
#include "mcu_upgrade.hpp"
#include "robot_unit.hpp"
#include "robot_unit/common.hpp"
#include "robot_unit/robot_head.hpp"
#include "udp_transport.hpp"
#include "unix_socket_server.hpp"
#include "nlohmann/json.hpp"

#include <chrono>
#include <algorithm>
#include <optional>
#include <sstream>
#include <array>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <fcntl.h>
#include <unistd.h>
#include <sys/stat.h>
#include <rclcpp_action/rclcpp_action.hpp>
#include <cmath>
#include <thread>
#include <vector>
#include <queue>
#include <mutex>
#include <condition_variable>
#include <functional>

using namespace std::chrono_literals;
using json = nlohmann::json;

class ThreadPool {
public:
    explicit ThreadPool(size_t thread_count) {
        threads_.reserve(thread_count);
        for (size_t i = 0; i < thread_count; ++i) {
            threads_.emplace_back([this]() {
                worker_loop();
            });
        }
    }

    ~ThreadPool() {
        shutdown();
    }

    // 禁止拷贝和移动
    ThreadPool(const ThreadPool&) = delete;
    ThreadPool& operator=(const ThreadPool&) = delete;
    ThreadPool(ThreadPool&&) = delete;
    ThreadPool& operator=(ThreadPool&&) = delete;

    template<typename F>
    void add_task(F&& task) {
        {
            std::unique_lock<std::mutex> lock(mutex_);
            if (!running_.load(std::memory_order_relaxed)) {
                return;  // 已停止，不再接受新任务
            }
            tasks_.emplace(std::forward<F>(task));
        }
        condition_.notify_one();
    }

    void shutdown() {
        // 使用 release 语义设置 running_ = false
        // 确保之前的所有写入对后续 acquire 可见
        running_.store(false, std::memory_order_release);
        condition_.notify_all();
        
        for (auto& thread : threads_) {
            if (thread.joinable()) {
                thread.join();
            }
        }
    }

    size_t active_tasks() const {
        return active_tasks_.load(std::memory_order_relaxed);
    }

    bool is_running() const {
        return running_.load(std::memory_order_acquire);
    }

private:
    void worker_loop() {
        // 使用 acquire 语义读取 running_
        // 确保能看到 shutdown() 中 release 之前的所有写入
        while (running_.load(std::memory_order_acquire)) {
            std::function<void()> task;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                condition_.wait(lock, [this]() {
                    // 等待期间使用 relaxed 即可，因为 condition_variable 本身有内存屏障
                    return !running_.load(std::memory_order_relaxed) || !tasks_.empty();
                });
                
                // 再次检查 running_，使用 acquire 确保同步
                if (!running_.load(std::memory_order_acquire) && tasks_.empty()) {
                    return;
                }
                
                if (tasks_.empty()) {
                    continue;
                }
                
                task = std::move(tasks_.front());
                tasks_.pop();
                active_tasks_.fetch_add(1, std::memory_order_relaxed);
            }
            
            // 执行任务（在锁外执行）
            task();
            
            active_tasks_.fetch_sub(1, std::memory_order_relaxed);
        }
    }

    std::vector<std::thread> threads_;
    std::queue<std::function<void()>> tasks_;
    std::mutex mutex_;
    std::condition_variable condition_;
    
    // 使用 atomic 并配合内存序使用
    std::atomic<bool> running_{true};
    std::atomic<size_t> active_tasks_{0};
};

namespace {

using CallbackGroupPtr = rclcpp::CallbackGroup::SharedPtr;

rclcpp::SubscriptionOptions subscription_options_for(const CallbackGroupPtr& callback_group) {
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group;
    return options;
}

int64_t steady_now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

double age_seconds_from_ns(int64_t stamp_ns) {
    if (stamp_ns <= 0) {
        return -1.0;
    }
    return static_cast<double>(steady_now_ns() - stamp_ns) / 1e9;
}

const char* arm_side_name(int side) {
    return (side == unit::LEFT_ARM) ? "left_arm" : "right_arm";
}

const char* hand_side_name(int side) {
    return (side == unit::LEFT_HAND) ? "left_hand" : "right_hand";
}

const char* channel_name(uint8_t channel) {
    switch (channel) {
    case unit::Normal:
        return "normal";
    case unit::Left_arm:
        return "left_arm";
    case unit::Chassis:
        return "chassis";
    case unit::Right_arm:
        return "right_arm";
    case unit::Alarm:
        return "alarm";
    case unit::Timer_Upload:
        return "Timer_Upload";
    default:
        return "unknown";
    }
}

bool is_hand_device(uint8_t device_id) {
    return device_id == LEFT_HAND_ID || device_id == RIGHT_HAND_ID;
}

bool is_head_device(uint8_t device_id) {
    return device_id == HEAD_V_ID || device_id == HEAD_H_ID;
}
bool is_foot_device(uint8_t device_id) {
    return device_id == unit::LEFT_FOOT || device_id == unit::RIGHT_FOOT;
}

bool is_arm_device_for_channel(uint8_t channel, uint8_t device_id) {
    if (channel == unit::Left_arm) {
        for (uint8_t joint_id : unit::Left_Arm_Joints) {
            if (joint_id == device_id) {
                return true;
            }
        }
        return false;
    }

    if (channel == unit::Right_arm) {
        for (uint8_t joint_id : unit::Right_Arm_Joints) {
            if (joint_id == device_id) {
                return true;
            }
        }
        return false;
    }

    return false;
}

std::string format_register_values(const std::vector<int16_t>& values) {
    std::string text;
    for (size_t i = 0; i < values.size(); ++i) {
        if (!text.empty()) {
            text += ", ";
        }
        text += std::to_string(values[i]);
    }
    return text;
}

// 格式化寄存器值为十进制和十六进制字符串
std::string format_register_values_hex(const std::vector<int16_t>& values, const std::string& label = "") {
    std::string dec_str;
    std::string hex_str;
    for (size_t i = 0; i < values.size(); ++i) {
        if (i > 0) {
            dec_str += ", ";
            hex_str += ", ";
        }
        dec_str += std::to_string(values[i]);
        char hex_buf[16];
        snprintf(hex_buf, sizeof(hex_buf), "0x%04X", static_cast<uint16_t>(values[i]));
        hex_str += hex_buf;
    }
    if (!label.empty()) {
        return label + " DEC: [" + dec_str + "] HEX: [" + hex_str + "]";
    }
    return "DEC: [" + dec_str + "] HEX: [" + hex_str + "]";
}

}  // namespace

RobotNode::RobotNode() : Node("robot_controller") {

    // 批量创建回调组
    auto create_callback_group = [this](const char* name) {
        return this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    };
    
    base_command_callback_group_ = create_callback_group("base_command");
    head_command_callback_group_ = create_callback_group("head_command");
    system_command_callback_group_ = create_callback_group("system_command");
    battery_query_callback_group_ = create_callback_group("battery_query");
    arm_joint_query_callback_group_ = create_callback_group("arm_joint_query");
    arm_state_query_callback_group_ = create_callback_group("arm_state_query");
    hand_joint_query_callback_group_ = create_callback_group("hand_joint_query");
    hand_state_query_callback_group_ = create_callback_group("hand_state_query");
    head_state_query_callback_group_ = create_callback_group("head_state_query");
    foot_state_query_callback_group_ = create_callback_group("foot_state_query");
    diagnostics_callback_group_ = create_callback_group("diagnostics");
    emergency_recovery_callback_group_ = create_callback_group("emergency_recovery");

    // 创建Unix Socket服务器
    std::string socket_path = declare_parameter<std::string>("unix_socket_path", "/tmp/my_asr_ipc.sock");
    unix_socket_srv_ = std::make_unique<unix_socket::UnixSocketServer>(
        socket_path,
        [this](const std::vector<uint8_t>& data, const sockaddr_un& client_addr) {
            this->on_unix_socket_data(data, client_addr);
        }
    );
    if (!unix_socket_srv_->isValid()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to create Unix socket server at: %s", socket_path.c_str());
        throw std::runtime_error("Failed to create Unix socket server");
    }
    // std::printf("Starting UnixSocketServer\n");
    unix_socket_srv_->start();
    RCLCPP_INFO(this->get_logger(), "Unix socket server started at: %s", socket_path.c_str());


    // 订阅 cmd_vel （geometry_msgs/msg/Twist）
    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel",
        rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
        std::bind(&RobotNode::set_cmd_vel_cb, this, std::placeholders::_1),
        subscription_options_for(base_command_callback_group_));
    // 订阅头部位置（Vector3: x=水平, y=垂直，z忽略）
    head_pos_sub_ = this->create_subscription<geometry_msgs::msg::Vector3>(
        "head_position", 
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
        std::bind(&RobotNode::set_head_pos_cb, this, std::placeholders::_1),
        subscription_options_for(head_command_callback_group_));
    // 订阅升级命令（JSON 字符串，包含版本/文件名/URL）
    upgrade_sub_ = this->create_subscription<std_msgs::msg::String>(
        "upgrade_request", 
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
        std::bind(&RobotNode::upgrade_cb, this, std::placeholders::_1),
        subscription_options_for(system_command_callback_group_));
    upgrade_status_pub_ = this->create_publisher<std_msgs::msg::String>(
        "upgrade_status",
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable().transient_local());
    // 订阅胸部控制命令（JSON 字符串，包含动作类型/参数）
    chest_sub_ = this->create_subscription<std_msgs::msg::String>(
        "aed_cmd",
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
        std::bind(&RobotNode::chest_cmd_cb, this, std::placeholders::_1),
        subscription_options_for(system_command_callback_group_));
    mcu_restart_sub_ = this->create_subscription<std_msgs::msg::String>(
        "mcu_restart",
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
        std::bind(&RobotNode::mcu_restart_cb, this, std::placeholders::_1),
        subscription_options_for(system_command_callback_group_));
    
    // 订阅 planner 发送的目标关节值（用于替代单片机反馈）
    planner_target_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
        "/robot_controller/planner_target_joints",
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
        std::bind(&RobotNode::planner_target_cb, this, std::placeholders::_1));
    
    // 发布 real_vel（用 Twist 表示实际速度）
    real_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "real_vel", 
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    battery_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>(
        "battery_state", 
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    alarm_pub_ = this->create_publisher<std_msgs::msg::String>(
        "alarm_state", 
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    left_hand_state_pub_ = this->create_publisher<robot_control_node::msg::HandSideState>(
        "left_hand_state", 
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    right_hand_state_pub_ = this->create_publisher<robot_control_node::msg::HandSideState>(
        "right_hand_state", 
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    // left_arm_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
    left_arm_state_pub_ = this->create_publisher<robot_control_node::msg::ArmSideState>(
        "left_arm_state", 
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    // right_arm_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
    right_arm_state_pub_ = this->create_publisher<robot_control_node::msg::ArmSideState>(
        "right_arm_state", 
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    foot_state_pub_ = this->create_publisher<robot_control_node::msg::FootSideState>(
        "foot_state", 
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    head_state_pub_ = this->create_publisher<robot_control_node::msg::HeadState>(
        "head_state", 
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    ultrasonic_pub_ = this->create_publisher<std_msgs::msg::Int16MultiArray>(
        "ultrasonic_ranges",
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    joint_state_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
        "joint_states",
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
	bed_wetting_pub_ = this->create_publisher<std_msgs::msg::String>(
        "bed_wetting_info",
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    // ---- STM32 开关机上报（0xFD 通道，均为一次性推送）----
    // 关机上报收到即 append+fdatasync 落盘；开机上报记录复位/异常现场。
    // 真机务必把 power_log_path 配到持久目录（/tmp 掉电即失）。
    power_log_path_ = declare_parameter<std::string>(
        "power_log_path", "/home/user/robot_log/power_info.log");
    shutdown_info_pub_ = this->create_publisher<std_msgs::msg::String>(
        "shutdown_info",
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
    boot_info_pub_ = this->create_publisher<std_msgs::msg::String>(
        "boot_info",
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable());

    // 创建UDP传输
    // Default to loopback for local testing (override via ROS params for real robot hardware).
    local_ip_ = declare_parameter<std::string>("local_ip", "192.168.0.201");
    local_port_ = declare_parameter<uint16_t>("local_port", 20000);
    remote_ip_ = declare_parameter<std::string>("remote_ip", "192.168.0.200");
    remote_port_ = declare_parameter<uint16_t>("remote_port", 1234);
    upgrade_server_host_ = declare_parameter<std::string>("upgrade_server_host", local_ip_);
    upgrade_http_port_ = declare_parameter<uint16_t>("upgrade_http_port", 4333);
    upgrade_http_timeout_sec_ = std::max(
        1.0, declare_parameter<double>("upgrade_http_timeout_sec", 120.0));
    const bool enable_udp_tx_log = declare_parameter<bool>("enable_udp_tx_log", false);
    const bool enable_udp_rx_log = declare_parameter<bool>("enable_udp_rx_log", false);
    RCLCPP_INFO(this->get_logger(), "[RobotNode] Creating UdpTransport: local=%s:%d, remote=%s:%d",
                local_ip_.c_str(), local_port_, remote_ip_.c_str(), remote_port_);
    udp_ = std::make_shared<udp::UdpTransport>(
        local_ip_, local_port_,
        remote_ip_, remote_port_,
        enable_udp_tx_log,
        enable_udp_rx_log
    );
	
	// 初始化线程池
    thread_pool_ = std::make_unique<ThreadPool>(8);
    // 初始化发布线程池
    //publish_thread_pool_ = std::make_unique<ThreadPool>(8);
	
    // 异步处理：使用 transport 的阻塞等待，避免双队列不一致
    udp_process_thread_ = std::thread([this]() {
        while (udp_processing_) {
            std::vector<uint8_t> pkt;
            if (!udp_->wait_and_pop(pkt, 2000)) {
                continue;
            }

            if (!pkt.empty()) {
                this->on_udp_packet(pkt);
            }
        }
    });
   
    //底盘配置参数
    unit::FootKinematicsConfig foot_config;
    foot_config.wheel_base_m = declare_parameter<float>("wheel_base_m", 0.349f);
    foot_config.wheel_diameter_m = declare_parameter<float>("wheel_diameter_m", 0.245f);
    foot_config.gear_ratio = declare_parameter<float>("gear_ratio", 50.0f);
    foot_config.encoder_counts_per_motor_rev =
        declare_parameter<double>("encoder_counts_per_motor_rev", 65536.0);
    foot_config.motor_rpm_limit = declare_parameter<float>("motor_rpm_limit", 3000.0f);
    foot_config.max_v = declare_parameter<float>("max_v", 0.3f);
    foot_config.max_w = declare_parameter<float>("max_w", 0.3f);
    foot_config.max_a = declare_parameter<float>("max_a", 0.5f);
    foot_config.max_alpha = declare_parameter<float>("max_alpha", 0.3f);
    foot_config.max_decel = declare_parameter<float>("max_decel", 0.7f);
    foot_config.max_alpha_decel = declare_parameter<float>("max_alpha_decel", 0.7f);

    //控制参数
    foot_update_rate_hz_ = declare_parameter<double>("foot_update_rate_hz", 20.0);
    cmd_timeout_sec_ = declare_parameter<double>("cmd_timeout_sec", 2.0);
    cmd_send_epsilon_ = declare_parameter<double>("cmd_send_epsilon", 1e-4);
    double arm_joint_state_rate_hz = declare_parameter<double>("arm_joint_state_rate_hz", 10.0);
    double hand_joint_state_rate_hz = declare_parameter<double>("hand_joint_state_rate_hz", 10.0);

    //
    left_hand_joint_names_.clear();
    right_hand_joint_names_.clear();
    left_arm_joint_names_.clear();
    right_arm_joint_names_.clear();
    for (std::size_t i = 0; i < unit::HAND_JOINTS_COUNT; ++i) {
        left_hand_joint_names_.push_back("left_hand_joint_" + std::to_string(i));
        right_hand_joint_names_.push_back("right_hand_joint_" + std::to_string(i));
    }
    left_arm_joint_names_ = {"l1_joint", "l2_joint", "l3_joint", "l4_joint"};
    right_arm_joint_names_ = {"r1_joint", "r2_joint", "r3_joint", "r4_joint"};
    left_rotate_wrist_joint_name_ = "l5_joint";
    right_rotate_wrist_joint_name_ = "r5_joint";


    //
    head_ = std::make_unique<unit::RobotHead>(udp_);
    head_->set_head_state_callback(
        [this](const unit::RobotHead::HeadState& st) {
            auto msg = robot_control_node::msg::HeadState();
            msg.header.stamp = this->get_clock()->now();
            msg.v_current_pos = st.v_current_pos;
            msg.h_current_pos = st.h_current_pos;
            msg.v_total_travel = st.v_total_travel;
            msg.h_total_travel = st.h_total_travel;

            head_state_pub_->publish(msg);

            RCLCPP_DEBUG(this->get_logger(), "Head v current: %d total: %d h current: %d, total: %d",
                             st.v_current_pos, st.v_total_travel, st.h_current_pos, st.h_total_travel);
        });
    //head_->query_head_positions();
    
    //
    chest_ = std::make_unique<unit::RobotChest>(udp_);
    
    //
    arm_ = std::make_shared<unit::RobotArm>(udp_);
    arm_->switch_servo_mode(unit::LEFT_ARM, 1);
    arm_->switch_servo_mode(unit::RIGHT_ARM, 1);
    arm_->set_arm_state_callback(
        [this](int side, const unit::RobotArm::ArmSideState& state) {
            arm_feedback_count_.fetch_add(1, std::memory_order_release);
            last_arm_feedback_time_ns_.store(steady_now_ns(), std::memory_order_release);
            
            // 发布臂消息
            auto msg = robot_control_node::msg::ArmSideState();
            msg.header.stamp = this->get_clock()->now();
            msg.arm_side = (side == unit::LEFT_ARM) ? "left_arm" : "right_arm";
            msg.joints.resize(unit::ARM_JOINTS_COUNT);
            for (std::size_t i = 0; i < unit::ARM_JOINTS_COUNT; ++i) {
                msg.joints[i].name = (side == unit::LEFT_ARM) ? left_arm_joint_names_[i] : right_arm_joint_names_[i];
                // JointState 只有 pos 字段，使用 current_pos 作为位置值
                msg.joints[i].pos = state.current_pos[i];
                //msg.joints[i].speed = state.speeds[i];
                msg.joints[i].servo_state = state.servo_states[i];
                //msg.joints[i].temperature = state.temperatures[i];
                msg.joints[i].run_state = state.run_states[i];
                msg.joints[i].error_code = state.error_codes[i];
            }

            if (side == unit::LEFT_ARM) {
                left_arm_state_pub_->publish(msg);
            } else {
                right_arm_state_pub_->publish(msg);
            }

            // 缓存手臂关节位置（由定时器统一发布）
            {
                std::lock_guard<std::mutex> lock(joint_state_cache_mutex_);
                for (std::size_t i = 0; i < unit::ARM_JOINTS_COUNT; ++i) {
                    double rad = ticks_to_rad(state.current_pos[i]);
                    if (side == unit::LEFT_ARM) {
                        left_arm_pos_cache_[i] = rad;
                    } else {
                        right_arm_pos_cache_[i] = rad;
                    }
                }
            }

            RCLCPP_DEBUG_THROTTLE(
                this->get_logger(), *this->get_clock(), 10000,
                "[moveit_diag] %s feedback received, first_joint_ticks=%d, first_joint_rad=%.4f",
                arm_side_name(side), state.current_pos[0], ticks_to_rad(state.current_pos[0]));    
        });

    arm_->enable_arm_state_reporting(unit::LEFT_ARM, 1);
    arm_->enable_arm_state_reporting(unit::RIGHT_ARM, 1);
    hand_ = std::make_shared<unit::RobotHand>(udp_);
    arm_action_srv_ = std::make_unique<ArmActionServer>(*this, arm_, hand_);
    arm_action_srv_->start();
    
    //
    hand_->set_hand_state_callback(
        [this](int hand_side, const unit::RobotHand::HandState& state) {
            hand_feedback_count_.fetch_add(1, std::memory_order_release);
            last_hand_feedback_time_ns_.store(steady_now_ns(), std::memory_order_release);
            // auto msg = sensor_msgs::msg::JointState();
            auto msg = robot_control_node::msg::HandSideState();
            msg.header.stamp = this->get_clock()->now();
            msg.name = (hand_side == unit::LEFT_HAND) ? "left_hand" : "right_hand";
            const auto& joints = state.joints;
            for (std::size_t i = 0; i < unit::RobotHand::ROTATE_WRIST; ++i) {
                msg.positions[i] = joints[i].positions;
                msg.velocities[i] = joints[i].speeds;
            }

            if (hand_side == unit::LEFT_HAND) {
                left_hand_state_pub_->publish(msg);
            } else {
                right_hand_state_pub_->publish(msg);
            }

            // 缓存手腕旋转关节位置（由定时器统一发布）
            // 将 uint16_t 解释为 int16_t（硬件发送的是有符号值）
            int16_t raw_pos = static_cast<int16_t>(state.joints[unit::RobotHand::ROTATE_WRIST].positions);
            {
                std::lock_guard<std::mutex> lock(joint_state_cache_mutex_);
                double rad = rotate_wrist_raw_to_rad(raw_pos);
                if (hand_side == unit::LEFT_HAND) {
                    // 如果设置了使用目标值标志，则跳过反馈更新
                    if (!left_use_target_for_rotate_wrist_.load(std::memory_order_release)) {
                        left_rotate_wrist_pos_cache_ = rad;
                    }
                } else {
                    // 如果设置了使用目标值标志，则跳过反馈更新
                    if (!right_use_target_for_rotate_wrist_.load(std::memory_order_release)) {
                        right_rotate_wrist_pos_cache_ = rad;
                    }
                }
            }

            RCLCPP_DEBUG_THROTTLE(
                this->get_logger(), *this->get_clock(), 10000,
                "[moveit_diag] %s wrist_raw feedback received, raw=%d, rad=%.4f (using_target=%s)",
                hand_side_name(hand_side),
                raw_pos,
                rotate_wrist_raw_to_rad(raw_pos),
                (hand_side == unit::LEFT_HAND) 
                    ? (left_use_target_for_rotate_wrist_.load(std::memory_order_release) ? "true" : "false")
                    : (right_use_target_for_rotate_wrist_.load(std::memory_order_release) ? "true" : "false"));
        });

    // hand_->switch_servo_mode(unit::LEFT_HAND, 1);
    // hand_->switch_servo_mode(unit::RIGHT_HAND, 1);
	hand_->enable_hand_state_reporting(unit::LEFT_HAND, 1);
    hand_->enable_hand_state_reporting(unit::RIGHT_HAND, 1);
    hand_action_srv_ = std::make_unique<HandActionServer>(*this, hand_);
    hand_action_srv_->start();
    left_follow_server_ = std::make_unique<MoveItFollowJointServer>(
        *this, arm_, hand_, unit::LEFT_ARM, left_arm_joint_names_, left_rotate_wrist_joint_name_,
        [this](int hand_side, int16_t raw_target) { this->update_rotate_wrist_cache(hand_side, raw_target); });
    right_follow_server_ = std::make_unique<MoveItFollowJointServer>(
        *this, arm_, hand_, unit::RIGHT_ARM, right_arm_joint_names_, right_rotate_wrist_joint_name_,
        [this](int hand_side, int16_t raw_target) { this->update_rotate_wrist_cache(hand_side, raw_target); });
    left_follow_server_->start("left_arm_group_controller/follow_joint_trajectory");
    right_follow_server_->start("right_arm_group_controller/follow_joint_trajectory");
    // arm_->query_motor_position(unit::LEFT_ARM);
    // arm_->query_motor_position(unit::RIGHT_ARM);
    // hand_->query_joint_positions(unit::LEFT_HAND);
    // hand_->query_joint_positions(unit::RIGHT_HAND);
    last_arm_query_time_ns_.store(steady_now_ns(), std::memory_order_relaxed);
    last_hand_query_time_ns_.store(steady_now_ns(), std::memory_order_relaxed);
    arm_position_query_count_.fetch_add(2, std::memory_order_relaxed);
    hand_position_query_count_.fetch_add(2, std::memory_order_relaxed);

    //
    foot_ = std::make_unique<unit::RobotFoot>(udp_);
    foot_->init(foot_config);
    foot_->switch_speed_mode(1);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    foot_->switch_servo_mode(1);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    foot_->enable_foot_state_reporting(1); // 开启底盘寄存器数据自动上报
    foot_->set_speed_data_callback(
        [this](const unit::RobotFoot::MotorSpeedData& data){
            // 1. 通过底盘几何模型把左右轮rpm转换成 v/w
            unit::VW vw = foot_->rpmToVW(data.left_rpm, data.right_rpm);
            // 2. 发布/real_vel
            geometry_msgs::msg::Twist real_vel_msg;
            real_vel_msg.linear.x = vw.v_mps;
            real_vel_msg.angular.z = vw.w_radps;

            real_vel_pub_->publish(real_vel_msg);

            RCLCPP_DEBUG(this->get_logger(),
                        "Real velocity - L:%d R:%d => v: %.3f m/s, w: %.3f rad/s",
                        data.left_rpm, data.right_rpm, vw.v_mps, vw.w_radps);
        });
    foot_->set_foot_state_callback(
        [this](const unit::RobotFoot::FootState& state){
            auto msg = robot_control_node::msg::FootSideState();
            msg.header.stamp = this->get_clock()->now();
            msg.joints.resize(2);
            for (std::size_t i = 0; i < 2; ++i) {
                msg.joints[i].name = (i == 0) ? "left_wheel" : "right_wheel";
                msg.joints[i].pos = state.positions[i];
                msg.joints[i].speed = state.speeds[i];
                msg.joints[i].servo_state = state.servo_states[i];
                //msg.joints[i].temperature = state.temperatures[i];
                msg.joints[i].run_state = state.run_states[i];
                msg.joints[i].error_code = state.error_codes[i];  
            }

            log_foot_wheel_faults_(msg);
            foot_state_pub_->publish(msg);
        });

    //启动底盘控制线程
    foot_->start_control_thread(foot_update_rate_hz_, cmd_timeout_sec_, cmd_send_epsilon_);

    //
    battery_ = std::make_unique<unit::RobotBattery>(udp_);
    battery_->switch_ultrasonic(1); // 默认开启超声波
    if (battery_) {
        battery_->set_battery_callback(
            [this](const unit::RobotBattery::BatteryState& state) {
                sensor_msgs::msg::BatteryState msg;
                msg.voltage = state.voltage;
                msg.current = state.current;
                msg.temperature = state.temperature;
                msg.percentage = state.SOC;
                msg.present = true;
                msg.power_supply_status = sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_UNKNOWN;
                msg.power_supply_health = sensor_msgs::msg::BatteryState::POWER_SUPPLY_HEALTH_UNKNOWN;
                msg.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_UNKNOWN;
                msg.charge = std::numeric_limits<float>::quiet_NaN();
                msg.capacity = std::numeric_limits<float>::quiet_NaN();
                msg.design_capacity = std::numeric_limits<float>::quiet_NaN();

                battery_pub_->publish(msg);
                RCLCPP_DEBUG(this->get_logger(),
                            "Battery state - V:%.2fV I:%.2fA T:%.1fC SOC:%.1f%% SOH:%.1f%%",
                            state.voltage, state.current, state.temperature, state.SOC, state.SOH);
            });
    }

    //
    alarm_ = std::make_unique<unit::RobotAlarmInfo>(udp_);
    if (alarm_) {
        alarm_->set_alarm_callback(
            [this](const unit::RobotAlarmInfo::AlarmState& st) {
                json j;
                auto add_state = [&j](const char* key, int v, const char* meaning0, const char* meaning1) {
                    json item;
                    item["value"] = v;
                    if (v == 0) item["state"] = meaning0;
                    else if (v == 1) item["state"] = meaning1;
                    else item["state"] = "unknown";
                    j[key] = item;
                };
                add_state("front_collision", st.front_collision, "blocked", "normal");
                add_state("back_collision", st.back_collision, "blocked", "normal");
                add_state("urgent_stop", st.urgent_stop, "pressed", "normal");
                add_state("charge_state", st.charge_state, "charged", "normal");
                std_msgs::msg::String msg;
                msg.data = j.dump();

                alarm_pub_->publish(msg);
                RCLCPP_DEBUG(this->get_logger(), "Alarm snapshot: %s", msg.data.c_str());
            }
        );
        alarm_->set_ultrasonic_callback(
            [this](const unit::RobotAlarmInfo::UltrasonicState& us) {
                if (us.valid == false) {
                    RCLCPP_WARN(this->get_logger(), "Ultrasonic data invalid");
                    return;
                }
                std_msgs::msg::Int16MultiArray msg;
                msg.data.reserve(us.ranges.size());
                for (const auto& v : us.ranges) {
                    msg.data.push_back(static_cast<int16_t>(v));
                }

                ultrasonic_pub_->publish(msg);
                RCLCPP_DEBUG(this->get_logger(), "Ultrasonic snapshot: [%d, %d, %d, %d, %d]", msg.data[0], msg.data[1], msg.data[2], msg.data[3], msg.data[4]);
            }
        );

        alarm_->set_bed_wetting_callback(
            [this](const unit::RobotAlarmInfo::BedWettingState & bs) {
                if (bs.bed_wetting_valid == false)
                {
                    RCLCPP_WARN(this->get_logger(), "bed wetting packet size is wrong");
                    return ;
                }

                auto final_content = std_msgs::msg::String();
                nlohmann::json j_content;
                std::string content;

		        std::string dev_num = unit::int16_to_hex_string(bs.web_wetting_vct[1]);
                dev_num.append(unit::int16_to_hex_string(bs.web_wetting_vct[2]));

                j_content["warning_type"] = bs.web_wetting_vct[0] >> 8;
                j_content["dev_type"] = bs.web_wetting_vct[0] & 0x00ff;
                j_content["dev_num"] = dev_num;
                j_content["heart_cycle"] = pow(256, 0) * (bs.web_wetting_vct[5] & 0x00ff) +
                                            pow(256, 1) * (bs.web_wetting_vct[5] >> 8) +
                                            pow(256, 2) * (bs.web_wetting_vct[4] & 0x00ff)+
                                            pow(256, 3) * (bs.web_wetting_vct[4] >> 8);

                j_content["electricity"] = bs.web_wetting_vct[6] >> 8;
                j_content["transmit_power"] = bs.web_wetting_vct[6] & 0x00ff;

                content = j_content.dump();
                
                RCLCPP_INFO(this->get_logger(), "content is %s", content.c_str());

                final_content.data = content;
                bed_wetting_pub_->publish(final_content);

            }
        );
        alarm_->set_urgent_pressed_callback(
            [this]() {
                RCLCPP_WARN(this->get_logger(), "Emergency Stop button PRESSED!");
                emergency_stop_button_pressed_.store(true, std::memory_order_release);
                emergency_pressed_.store(true, std::memory_order_release);
                emergency_recovery_pending_.store(false, std::memory_order_release);
                emergency_recovery_deadline_ns_.store(0, std::memory_order_release);
                if (foot_) {
                    foot_->stop_control_thread();
                }
            }
        );

        alarm_->set_urgent_released_callback(
            [this]() {
                RCLCPP_INFO(this->get_logger(), "Emergency Stop button RELEASED!");
                emergency_stop_button_pressed_.store(false, std::memory_order_release);
                schedule_emergency_recovery();
            }
        );
    }

    battery_timer_ = this->create_wall_timer(
        std::chrono::minutes(1),
        std::bind(&RobotNode::on_battery_timer, this),
        battery_query_callback_group_
    );

    const auto arm_joint_state_period = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double>(1.0 / std::max(arm_joint_state_rate_hz, 1.0)));
    arm_joint_state_timer_ = this->create_wall_timer(
        arm_joint_state_period,
        [this]() {
            if (!arm_ || emergency_pressed_) {
                return;
            }
            last_arm_query_time_ns_.store(steady_now_ns(), std::memory_order_relaxed);
            arm_position_query_count_.fetch_add(2, std::memory_order_relaxed);
            // arm_->query_motor_position(unit::LEFT_ARM);
            // arm_->query_motor_position(unit::RIGHT_ARM);
        },
        arm_joint_query_callback_group_
    );

    const auto hand_joint_state_period = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double>(1.0 / std::max(hand_joint_state_rate_hz, 1.0)));
    hand_joint_state_timer_ = this->create_wall_timer(
        hand_joint_state_period,
        [this]() {
            if (!hand_ || emergency_pressed_) {
                return;
            }
            // hand_->query_joint_positions(unit::LEFT_HAND);
            // hand_->query_joint_positions(unit::RIGHT_HAND);
        },
        hand_joint_query_callback_group_
    );

    joint_state_diagnostic_timer_ = this->create_wall_timer(
        std::chrono::seconds(2),
        std::bind(&RobotNode::on_joint_state_diagnostic_timer, this),
        diagnostics_callback_group_
    );

    hand_state_timer_ = this->create_wall_timer(
        std::chrono::seconds(10),
        std::bind(&RobotNode::on_hand_state_timer, this),
        hand_state_query_callback_group_
    );

    arm_state_timer_ = this->create_wall_timer(
        std::chrono::seconds(5),
        std::bind(&RobotNode::on_arm_state_timer, this),
        arm_state_query_callback_group_
    );

    head_state_timer_ = this->create_wall_timer(
        std::chrono::seconds(5),
        std::bind(&RobotNode::on_head_state_timer, this),
        head_state_query_callback_group_
    );

    foot_state_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(50),
        std::bind(&RobotNode::on_foot_state_timer, this),
        foot_state_query_callback_group_
    );

    // joint_state 发布定时器 (50Hz)
    joint_state_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&RobotNode::on_joint_state_timer, this),
        diagnostics_callback_group_
    );

    emergency_recovery_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&RobotNode::on_emergency_recovery_timer, this),
        emergency_recovery_callback_group_
    );
    upgrade_timeout_timer_ = this->create_wall_timer(
        std::chrono::seconds(1),
        std::bind(&RobotNode::on_upgrade_timeout_, this),
        system_command_callback_group_
    );

    RCLCPP_INFO(get_logger(),
            "robot_controller started, local %s:%d -> remote %s:%d",
            local_ip_.c_str(), local_port_,
            remote_ip_.c_str(), remote_port_);

    // 回读最近的开关机上报（跨重启追查掉电/复位），并打印本功能订阅信息
    log_last_power_records_();
    RCLCPP_INFO(get_logger(),
            "开关机上报: 监听 0xFD 关机[0x00A0,0x00A3) / 开机[0x0380,0x0393)；"
            "共用落盘 %s；topic /shutdown_info、/boot_info",
            power_log_path_.c_str());
}

RobotNode::~RobotNode() {
    RCLCPP_INFO(this->get_logger(), "RobotNode shutting down...");
    
    // 1. 首先停止所有定时器 (通知 Executor 不再调度)
    emergency_recovery_timer_->cancel();
    upgrade_timeout_timer_->cancel();
    joint_state_timer_->cancel();
    battery_timer_->cancel();
    // ... 取消其他所有定时器
    
    // 2. 停止急停检测
    emergency_recovery_pending_.store(false, std::memory_order_release);
    emergency_recovery_running_.store(false, std::memory_order_release);
    
    // 3. 停止底盘控制线程
    if (foot_) {
        foot_->stop_control_thread();
    }
    
    // 4. 停止 Unix Socket 服务器
    if (unix_socket_srv_) {
        unix_socket_srv_->stop();
    }
    
    // 5. 停止 UDP 处理线程 (必须在销毁 thread_pool_ 之前)
    udp_processing_ = false;
    if (udp_process_thread_.joinable()) {
        udp_process_thread_.join();
    }
    
    // 6. 停止 ThreadPool (所有排队的任务将不再执行)
    if (thread_pool_) {
        thread_pool_->shutdown();
        thread_pool_.reset();
    }
    
    // 7. 最后销毁其他成员 (此时不会有新的回调)
    // udp_.reset();
    // foot_.reset();
    // arm_.reset();
    // hand_.reset();
    // head_.reset();
    // chest_.reset();
    // battery_.reset();
    // alarm_.reset();
    
    RCLCPP_INFO(this->get_logger(), "RobotNode shutdown complete.");
    // // 1. 首先停止线程池 - 这是最关键的一步！
    // // 必须确保所有线程池任务都停止后再销毁其他成员
    // if (thread_pool_) {
    //     thread_pool_->shutdown();
    //     thread_pool_.reset();
    // }

    // emergency_recovery_pending_.store(false, std::memory_order_relaxed);
    // emergency_recovery_running_.store(false, std::memory_order_relaxed);
    // if (emergency_recovery_timer_) {
    //     emergency_recovery_timer_->cancel();
    // }
    // if (foot_) {
    //     foot_->stop_control_thread();
    // }

    // // 停止Unix Socket服务器
    // if (unix_socket_srv_) {
    //     unix_socket_srv_->stop();
    // }

    // // 停止 UDP 队列线程
    // udp_processing_ = false;
    // if (udp_process_thread_.joinable()) {
    //     udp_process_thread_.join();
    // }
    // if (udp_) {
    //     udp_.reset();
    // }

    // RCLCPP_INFO(this->get_logger(), "robot_controller shutdown complete.");
}

double RobotNode::ticks_to_rad(int32_t ticks) const {
    // Inverse of build_motor_angle_frame(): pos = -(32768/360) * angle_deg * 100
    // => rad = ticks * (-pi / 1,638,400)
    static constexpr double kPi = 3.14159265358979323846;
    static constexpr double kTicksToRad = -kPi / 1638400.0;
    return static_cast<double>(ticks) * kTicksToRad;
}

double RobotNode::rotate_wrist_raw_to_rad(int16_t raw) const {
    static constexpr double kPi = 3.14159265358979323846;
    static constexpr double kRotateWristMinRad = -kPi / 2.0;
    static constexpr double kRotateWristMaxRad = kPi / 2.0;
    static constexpr double kRotateWristMinRaw = 500.0;
    static constexpr double kRotateWristMaxRaw = 3800.0;
    const double clamped = std::clamp(static_cast<double>(raw), kRotateWristMinRaw, kRotateWristMaxRaw);
    const double ratio = (clamped - kRotateWristMinRaw) / (kRotateWristMaxRaw - kRotateWristMinRaw);
    return kRotateWristMinRad + ratio * (kRotateWristMaxRad - kRotateWristMinRad);
}

void RobotNode::update_rotate_wrist_cache(int hand_side, int16_t raw_target) {
    std::lock_guard<std::mutex> lock(joint_state_cache_mutex_);
    double rad = rotate_wrist_raw_to_rad(raw_target);
    if (hand_side == unit::LEFT_HAND) {
        left_rotate_wrist_target_cache_ = rad;
        left_use_target_for_rotate_wrist_.store(true, std::memory_order_release);
    } else {
        right_rotate_wrist_target_cache_ = rad;
        right_use_target_for_rotate_wrist_.store(true, std::memory_order_release);
    }
    RCLCPP_INFO(this->get_logger(), 
                 "Updated rotate_wrist target cache for %s: raw=%d, rad=%.4f (will use target instead of feedback)",
                 (hand_side == unit::LEFT_HAND) ? "left" : "right",
                 raw_target, rad);
}

double RobotNode::palm_raw_to_rad(uint16_t raw) const {
    static constexpr double kPalmMinRad = -1.57;
    static constexpr double kPalmMaxRad = 1.57;
    static constexpr double kPalmMinRaw = 700.0;
    static constexpr double kPalmMaxRaw = 1500.0;
    const double clamped = std::clamp(static_cast<double>(raw), kPalmMinRaw, kPalmMaxRaw);
    const double ratio = (clamped - kPalmMinRaw) / (kPalmMaxRaw - kPalmMinRaw);
    return kPalmMinRad + ratio * (kPalmMaxRad - kPalmMinRad);
}

void RobotNode::publish_combined_joint_state() {
    if (!joint_state_pub_) {
        return;
    }

    std::lock_guard<std::mutex> lock(joint_state_cache_mutex_);

    // 检查左臂是否所有关节都有值 (l1-l4 + l5)
    bool left_arm_complete = true;
    for (std::size_t i = 0; i < left_arm_pos_cache_.size(); ++i) {
        if (!left_arm_pos_cache_[i].has_value()) {
            left_arm_complete = false;
            break;
        }
    }
    bool left_wrist_complete = left_rotate_wrist_pos_cache_.has_value();

    // 检查右臂是否所有关节都有值 (r1-r4 + r5)
    bool right_arm_complete = true;
    for (std::size_t i = 0; i < right_arm_pos_cache_.size(); ++i) {
        if (!right_arm_pos_cache_[i].has_value()) {
            right_arm_complete = false;
            break;
        }
    }
    bool right_wrist_complete = right_rotate_wrist_pos_cache_.has_value();

    // 发布左臂 (l1-l5)
    if (left_arm_complete && left_wrist_complete) {
        sensor_msgs::msg::JointState js_left;
        js_left.header.stamp = this->get_clock()->now();
        for (std::size_t i = 0; i < left_arm_pos_cache_.size(); ++i) {
            js_left.name.push_back(left_arm_joint_names_[i]);
            js_left.position.push_back(left_arm_pos_cache_[i].value());
        }
        js_left.name.push_back(left_rotate_wrist_joint_name_);
        // 如果设置了使用目标值标志，则使用目标值缓存
        if (left_use_target_for_rotate_wrist_.load(std::memory_order_relaxed) && 
            left_rotate_wrist_target_cache_.has_value()) {
            js_left.position.push_back(left_rotate_wrist_target_cache_.value());
        } else {
            js_left.position.push_back(left_rotate_wrist_pos_cache_.value());
        }
        joint_state_pub_->publish(js_left);
        record_joint_state_publish("left_arm", js_left);
    }

    // 发布右臂 (r1-r5)
    if (right_arm_complete && right_wrist_complete) {
        sensor_msgs::msg::JointState js_right;
        js_right.header.stamp = this->get_clock()->now();
        for (std::size_t i = 0; i < right_arm_pos_cache_.size(); ++i) {
            js_right.name.push_back(right_arm_joint_names_[i]);
            js_right.position.push_back(right_arm_pos_cache_[i].value());
        }
        js_right.name.push_back(right_rotate_wrist_joint_name_);
        // 如果设置了使用目标值标志，则使用目标值缓存
        if (right_use_target_for_rotate_wrist_.load(std::memory_order_relaxed) && 
            right_rotate_wrist_target_cache_.has_value()) {
            js_right.position.push_back(right_rotate_wrist_target_cache_.value());
        } else {
            js_right.position.push_back(right_rotate_wrist_pos_cache_.value());
        }
        joint_state_pub_->publish(js_right);
        record_joint_state_publish("right_arm", js_right);
    }
}

void RobotNode::record_joint_state_publish(const char* source, const sensor_msgs::msg::JointState& msg) {
    joint_state_publish_count_.fetch_add(1, std::memory_order_relaxed);
    last_joint_state_publish_time_ns_.store(steady_now_ns(), std::memory_order_relaxed);
    last_joint_state_ros_stamp_ns_.store(rclcpp::Time(msg.header.stamp).nanoseconds(), std::memory_order_relaxed);

    bool use_sim_time = false;
    this->get_parameter("use_sim_time", use_sim_time);
    // RCLCPP_INFO_THROTTLE(
    //     this->get_logger(), *this->get_clock(), 3000,
    //     "[moveit_diag] /joint_states published from %s, names=%zu, stamp=%.3f, subscribers=%zu, use_sim_time=%s",
    //     source,
    //     msg.name.size(),
    //     rclcpp::Time(msg.header.stamp).seconds(),
    //     joint_state_pub_ ? joint_state_pub_->get_subscription_count() : 0U,
    //     use_sim_time ? "true" : "false");
}

void RobotNode::set_cmd_vel_cb(const geometry_msgs::msg::Twist::SharedPtr msg) {
    if (!foot_) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
            "Foot module not initialized, cannot set velocity");
        return;
    }
    foot_->set_target_velocity(
        static_cast<float>(msg->linear.x),
        static_cast<float>(msg->angular.z)
    );
}

void RobotNode::set_head_pos_cb(const geometry_msgs::msg::Vector3::SharedPtr msg) {
    if (!head_) {
        RCLCPP_WARN(this->get_logger(), "Head module not initialized");
        return;
    }
    RCLCPP_INFO(this->get_logger(), "Received /head_position: x=%.3f y=%.3f z=%.3f", msg->x, msg->y, msg->z);
    // x: 水平（左右），y: 垂直（上下）
    // 0.1 -> 100，0.3 -> 300，0.6 -> 600（带符号，叠加在当前值上）；绝对值>1则直接作为 position 目标
    auto level_to_step = [](double v) -> int {
        const double eps = 1e-3;
        const double av = std::abs(v);
        int step = 0;
        if (av < eps) {
            return 0;
        } else if (std::abs(av - 0.1) < eps) {
            step = 100;
        } else if (std::abs(av - 0.3) < eps) {
            step = 300;
        } else if (std::abs(av - 0.6) < eps) {
            step = 600;
        }
        return (v >= 0.0) ? -step : step;
    };

    const double hx = msg->x;
    const double vy = msg->y;
    if (hx == 0 && vy == 0) {
        // RCLCPP_INFO(this->get_logger(), "Head command ignored: zero input");
        return;
    }   

    // 绝对值>1 当作直接设置位置；否则当作步进增量
    if (std::abs(hx) > 1.0 || std::abs(vy) > 1.0) {
        std::optional<int> target_h;
        std::optional<int> target_v;
        if (std::abs(hx) > 1.0) target_h = static_cast<int>(hx);
        if (std::abs(vy) > 1.0) target_v = static_cast<int>(vy);

        if (target_h) head_->set_head_position(HEAD_H_ID, *target_h);
        if (target_v) head_->set_head_position(HEAD_V_ID, *target_v);

        RCLCPP_INFO(this->get_logger(),
                    "Head absolute command: hx=%.3f -> %s , vy=%.3f -> %s",
                    hx, target_h ? std::to_string(*target_h).c_str() : "none",
                    vy, target_v ? std::to_string(*target_v).c_str() : "none");
        return;
    }

    // 步进模式
    const int horiz_delta = level_to_step(hx);
    const int vert_delta  = level_to_step(vy);
    if (horiz_delta == 0 && vert_delta == 0) {
        RCLCPP_INFO(this->get_logger(), "Head command ignored: zero delta (hx=%.3f vy=%.3f)", hx, vy);
        return;
    }

    head_->apply_step_delta(horiz_delta, vert_delta);
    RCLCPP_INFO(this->get_logger(),
                "Head delta command: hx=%.3f->%d vy=%.3f->%d",
                hx, horiz_delta, vy, vert_delta);
}

void RobotNode::upgrade_cb(const std_msgs::msg::String::SharedPtr msg) {
    std::string request_id;
    std::string file;
    try {
        auto json = nlohmann::json::parse(msg->data);
        request_id = json.value("requestId", "");
        std::string version = json.value("version", "");
        file = json.value("file", "");
        std::string url = json.value("url", "");
        if (version.empty() || file.empty() || url.empty()) {
            throw std::invalid_argument("升级请求缺少 version/file/url");
        }
        if (request_id.empty()) {
            // 兼容机器人现行 task service，其升级消息尚未携带 requestId。
            request_id = "local-" + std::to_string(this->get_clock()->now().nanoseconds());
        }
        if (file.find('/') != std::string::npos || file.find('\\') != std::string::npos ||
            file == "." || file == "..") {
            throw std::invalid_argument("升级文件名不安全");
        }
        if (!url.empty() && url.back() != '/') url.push_back('/');
        auto targets = mcu_upgrade::targets_for_file(file);
        if (targets.size() != 1) {
            throw std::invalid_argument("不支持的 MCU 升级文件: " + file);
        }

        uint32_t file_size = 0;
        const auto checksum = mcu_upgrade::additive_checksum(url + file, file_size);
        {
            std::lock_guard<std::mutex> lock(upgrade_mutex_);
            if (upgrade_active_) {
                throw std::runtime_error("已有 MCU 升级正在进行");
            }
            upgrade_target_ = targets.front();
            upgrade_request_id_ = request_id;
            upgrade_file_name_ = file;
            upgrade_checksum_ = checksum;
            upgrade_file_size_ = file_size;
            upgrade_http_progress_ = 255;
            upgrade_http_deadline_ns_ = 0;
            upgrade_http_complete_ = false;
            upgrade_device_progress_.clear();
            upgrade_completed_devices_.clear();
            upgrade_command_acknowledged_ = false;
            upgrade_active_ = true;
        }
        RCLCPP_INFO(this->get_logger(),
                    "MCU upgrade ready: version=%s file=%s size=%u checksum=0x%04X type=%u port=%u",
                    version.c_str(), file.c_str(), file_size, checksum,
                    targets.front().device_type, targets.front().port);
        send_upgrade_command_();
    } catch (const std::exception& e) {
        RCLCPP_ERROR(this->get_logger(), "MCU upgrade request rejected: %s", e.what());
        nlohmann::json status = {{"requestId", request_id}, {"file", file},
                                 {"state", "REJECTED"}, {"step", "升级请求被拒绝"},
                                 {"message", e.what()}};
        std_msgs::msg::String message;
        message.data = status.dump();
        upgrade_status_pub_->publish(message);
    }
}

void RobotNode::send_upgrade_command_() {
    std::vector<uint8_t> frame;
    mcu_upgrade::Target target{};
    {
        std::lock_guard<std::mutex> lock(upgrade_mutex_);
        if (!upgrade_active_) return;
        target = upgrade_target_;
        frame = mcu_upgrade::build_upgrade_frame(
            target, upgrade_checksum_, upgrade_file_size_, upgrade_server_host_,
            upgrade_http_port_, upgrade_file_name_);
        upgrade_http_deadline_ns_ = steady_now_ns() + static_cast<int64_t>(
            upgrade_http_timeout_sec_ * 1e9);
    }
    std::ostringstream command_hex;
    command_hex << std::hex << std::uppercase << std::setfill('0');
    for (size_t index = 0; index < frame.size(); ++index) {
        if (index > 0) command_hex << ' ';
        command_hex << std::setw(2) << static_cast<unsigned int>(frame[index]);
    }
    RCLCPP_INFO(this->get_logger(), "MCU upgrade command (%zu bytes): %s",
                frame.size(), command_hex.str().c_str());
    if (!udp_->send_data(frame)) {
        {
            std::lock_guard<std::mutex> lock(upgrade_mutex_);
            upgrade_active_ = false;
            upgrade_http_deadline_ns_ = 0;
        }
        RCLCPP_ERROR(this->get_logger(), "发送 MCU 升级指令失败");
        publish_upgrade_status_("FAILED", "发送升级指令失败");
        return;
    }
    RCLCPP_INFO(this->get_logger(),
                "已发送 MCU 升级指令: type=%u port=%u devices=%zu http=%s:%u/%s",
                target.device_type, target.port, target.device_ids.size(), upgrade_server_host_.c_str(),
                upgrade_http_port_, upgrade_file_name_.c_str());
    publish_upgrade_status_("COMMAND_SENT", "升级指令已发送，等待 STM32 应答");
}

void RobotNode::handle_upgrade_ack_() {
    {
        std::lock_guard<std::mutex> lock(upgrade_mutex_);
        if (!upgrade_active_ || upgrade_command_acknowledged_) return;
        upgrade_command_acknowledged_ = true;
    }
    publish_upgrade_status_("COMMAND_ACKNOWLEDGED", "STM32 已处理升级指令，等待下载进度");
}

void RobotNode::handle_upgrade_progress_(const mcu_upgrade::Progress& progress) {
    bool duplicate = false;
    bool finished = false;
    std::string state;
    std::string step;
    {
        std::lock_guard<std::mutex> lock(upgrade_mutex_);
        if (!upgrade_active_) return;
        if (progress.device_type != upgrade_target_.device_type ||
            progress.checksum != upgrade_checksum_ || progress.file_size != upgrade_file_size_) {
            RCLCPP_WARN(this->get_logger(),
                        "忽略不属于当前升级的进度: type=%u checksum=0x%04X size=%u",
                        progress.device_type, progress.checksum, progress.file_size);
            return;
        }
        if (progress.status == 2) {
            upgrade_active_ = false;
            upgrade_http_deadline_ns_ = 0;
            state = "FAILED";
            step = "STM32 报告下载或校验失败";
        } else if (progress.stage == 1) {
            if (progress.device_address != 0) return;
            duplicate = upgrade_http_progress_ == progress.percent;
            upgrade_http_progress_ = progress.percent;
            if (mcu_upgrade::http_download_complete(progress.percent)) {
                upgrade_http_complete_ = true;
                upgrade_http_deadline_ns_ = 0;
                finished = true;
                upgrade_active_ = false;
                state = "TRANSFER_COMPLETED";
                step = "HTTP 下载达到 95%，升级传输完成";
            } else {
                state = "HTTP_DOWNLOADING";
                step = "STM32 正在通过 HTTP 下载固件";
            }
        } else {
            if (std::find(upgrade_target_.device_ids.begin(), upgrade_target_.device_ids.end(),
                          progress.device_address) == upgrade_target_.device_ids.end()) {
                RCLCPP_WARN(this->get_logger(), "忽略非目标设备的升级进度: address=%u",
                            progress.device_address);
                return;
            }
            const auto found = upgrade_device_progress_.find(progress.device_address);
            duplicate = found != upgrade_device_progress_.end() && found->second == progress.percent;
            upgrade_device_progress_[progress.device_address] = progress.percent;
            if (progress.percent == 100) upgrade_completed_devices_.insert(progress.device_address);
            state = "YMODEM_TRANSFERRING";
            step = "STM32 正在通过 Y-Modem 传输固件（不参与完成判定）";
        }
    }
    if (duplicate) return;
    publish_upgrade_status_(state, step, &progress, finished);
}

void RobotNode::on_upgrade_timeout_() {
    uint8_t last_percent = 0;
    {
        std::lock_guard<std::mutex> lock(upgrade_mutex_);
        if (!upgrade_active_ || upgrade_http_complete_ || upgrade_http_deadline_ns_ == 0 ||
            steady_now_ns() < upgrade_http_deadline_ns_) {
            return;
        }
        last_percent = upgrade_http_progress_ == 255 ? 0 : upgrade_http_progress_;
        upgrade_active_ = false;
        upgrade_http_deadline_ns_ = 0;
    }
    publish_upgrade_status_(
        "FAILED",
        "HTTP 下载超时，最后进度 " + std::to_string(last_percent) + "%（要求至少 95%）");
}

void RobotNode::publish_upgrade_status_(const std::string& state, const std::string& step,
                                        const mcu_upgrade::Progress* progress, bool finished) {
    nlohmann::json status;
    {
        std::lock_guard<std::mutex> lock(upgrade_mutex_);
        std::vector<uint16_t> completed_ids(
            upgrade_completed_devices_.begin(), upgrade_completed_devices_.end());
        std::sort(completed_ids.begin(), completed_ids.end());
        status = {{"requestId", upgrade_request_id_}, {"state", state}, {"step", step},
                  {"file", upgrade_file_name_},
                  {"deviceType", upgrade_target_.device_type}, {"port", upgrade_target_.port},
                  {"targetIds", upgrade_target_.device_ids},
                  {"completedIds", completed_ids},
                  {"checksum", upgrade_checksum_}, {"fileSize", upgrade_file_size_},
                  {"httpPercent", upgrade_http_progress_ == 255 ? 0 : upgrade_http_progress_},
                  {"commandAcknowledged", upgrade_command_acknowledged_},
                  {"finished", finished}};
    }
    if (progress) {
        status["mcuStatus"] = progress->status;
        status["stage"] = progress->stage;
        status["percent"] = progress->percent;
        status["deviceAddress"] = progress->device_address;
    }
    std_msgs::msg::String message;
    message.data = status.dump();
    upgrade_status_pub_->publish(message);
    RCLCPP_INFO(this->get_logger(), "MCU upgrade state=%s step=%s", state.c_str(), step.c_str());
}

void RobotNode::mcu_restart_cb(const std_msgs::msg::String::SharedPtr msg) {
    if (!msg || msg->data != "restart_mcu") {
        RCLCPP_WARN(this->get_logger(), "Unknown MCU restart command: '%s'",
                    msg ? msg->data.c_str() : "");
        return;
    }
    if (!battery_) {
        RCLCPP_ERROR(this->get_logger(), "MCU restart ignored: battery module not ready");
        return;
    }
    RCLCPP_INFO(this->get_logger(), "restart mcu from topic");
    battery_->restart_mcu();
}

void RobotNode::chest_cmd_cb(const std_msgs::msg::String::SharedPtr msg) {
    const auto& cmd = msg->data;
    if (cmd == "open") {
        if (chest_) {
            chest_->open();
        }
    } else if (cmd == "close") {
        if (chest_) {
            chest_->close();
        }
    } else {
        RCLCPP_WARN(this->get_logger(), "Unknown AED command: %s", cmd.c_str());
    }
    RCLCPP_DEBUG(this->get_logger(), "AED command received: %s", cmd.c_str());
}

void RobotNode::planner_target_cb(const sensor_msgs::msg::JointState::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(joint_state_cache_mutex_);
    
    for (size_t i = 0; i < msg->name.size(); ++i) {
        const std::string& joint_name = msg->name[i];
        double position = msg->position[i];
        
        if (joint_name == left_rotate_wrist_joint_name_) {
            left_rotate_wrist_target_cache_ = position;
            left_use_target_for_rotate_wrist_.store(true, std::memory_order_release);
            RCLCPP_INFO(this->get_logger(), 
                        "Received planner target for %s: %.4f rad (using_target=true)",
                        joint_name.c_str(), position);
        } else if (joint_name == right_rotate_wrist_joint_name_) {
            right_rotate_wrist_target_cache_ = position;
            right_use_target_for_rotate_wrist_.store(true, std::memory_order_release);
            RCLCPP_INFO(this->get_logger(), 
                        "Received planner target for %s: %.4f rad (using_target=true)",
                        joint_name.c_str(), position);
        }
    }
}

void RobotNode::on_battery_timer() {
    if (!battery_) {
        RCLCPP_WARN(this->get_logger(), "Battery module not initialized");
        return;
    }

    if (emergency_pressed_) {
        RCLCPP_WARN(this->get_logger(), "Emergency pressed, skipping battery query");
        return;
    }

    //battery_->query_battery_all_states();
    RCLCPP_DEBUG(this->get_logger(), "Battery status query not triggered now");
}

void RobotNode::on_hand_state_timer() {
    if (!hand_) {
        RCLCPP_WARN(this->get_logger(), "Hand module not initialized");
        return;
    }

    if (emergency_pressed_) {
        RCLCPP_WARN(this->get_logger(), "Emergency pressed, skipping hand query");
        return;
    }

    // hand_->query_all_states(unit::LEFT_HAND);
    // hand_->query_all_states(unit::RIGHT_HAND);
    RCLCPP_DEBUG(this->get_logger(), "Hand status query triggered");
}

void RobotNode::on_arm_state_timer() {
    if (!arm_) {
        RCLCPP_WARN(this->get_logger(), "Arm module not initialized");
        return;
    }

    if (emergency_pressed_) {
        RCLCPP_WARN(this->get_logger(), "Emergency pressed, skipping arm query");
        return;
    }

    // arm_->query_arm_state(unit::LEFT_ARM);
    // arm_->query_arm_state(unit::RIGHT_ARM);

    RCLCPP_DEBUG(this->get_logger(), "Arm status query triggered");
}

void RobotNode::on_head_state_timer(){
    if (!head_) {
        RCLCPP_WARN(this->get_logger(), "Head module not initialized");
        return;
    }

    if (emergency_pressed_) {
        RCLCPP_WARN(this->get_logger(), "Emergency pressed, skipping head query");
        return;
    }

    //head_->query_head_positions();
    RCLCPP_DEBUG(this->get_logger(), "Head state query triggered");
}

void RobotNode::log_foot_wheel_faults_(const robot_control_node::msg::FootSideState& msg) {
    if (msg.joints.size() < 2) {
        return;
    }

    bool changed = !foot_error_codes_seen_;
    bool had_fault = false;
    bool faulted = false;
    for (std::size_t i = 0; i < 2; ++i) {
        const int16_t code = msg.joints[i].error_code;
        if (foot_error_codes_seen_ && foot_error_codes_[i] != 0) {
            had_fault = true;
        }
        if (!foot_error_codes_seen_ || code != foot_error_codes_[i]) {
            changed = true;
        }
        foot_error_codes_[i] = code;
        if (code != 0) {
            faulted = true;
        }
    }
    foot_error_codes_seen_ = true;
    if (!changed && !faulted) {
        return;
    }

    std::ostringstream detail;
    detail << std::dec;
    for (std::size_t i = 0; i < 2; ++i) {
        if (i != 0) {
            detail << "; ";
        }
        const auto code = static_cast<uint16_t>(msg.joints[i].error_code);
        detail << msg.joints[i].name
               << " error=" << static_cast<int>(msg.joints[i].error_code)
               << "/0x" << std::hex << std::uppercase << std::setw(4) << std::setfill('0') << code
               << std::dec << std::setfill(' ')
               << " servo=" << msg.joints[i].servo_state
               << " run=" << msg.joints[i].run_state
               << " speed=" << msg.joints[i].speed;
    }

    if (!faulted) {
        if (had_fault) {
            RCLCPP_INFO(this->get_logger(), "FOOT_WHEEL_FAULT cleared: %s", detail.str().c_str());
        }
        return;
    }
    if (changed) {
        RCLCPP_WARN(this->get_logger(), "FOOT_WHEEL_FAULT: %s", detail.str().c_str());
        return;
    }
    RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 30000,
        "FOOT_WHEEL_FAULT: %s", detail.str().c_str());
}

void RobotNode::on_foot_state_timer(){
    if (!foot_) {
        RCLCPP_WARN(this->get_logger(), "Foot module not initialized");
        return;
    }

    if (emergency_pressed_) {
        RCLCPP_WARN(this->get_logger(), "Emergency pressed, skipping foot query");
        return;
    }
   
    //foot_->query_foot_state();
    RCLCPP_DEBUG(this->get_logger(), "Foot state query triggered");
}

void RobotNode::on_joint_state_timer() {
    publish_combined_joint_state();
}

void RobotNode::on_joint_state_diagnostic_timer() {
    const auto arm_queries = arm_position_query_count_.load(std::memory_order_relaxed);
    const auto hand_queries = hand_position_query_count_.load(std::memory_order_relaxed);
    const auto arm_feedback = arm_feedback_count_.load(std::memory_order_relaxed);
    const auto hand_feedback = hand_feedback_count_.load(std::memory_order_relaxed);
    const auto joint_pubs = joint_state_publish_count_.load(std::memory_order_relaxed);

    const double arm_query_age = age_seconds_from_ns(last_arm_query_time_ns_.load(std::memory_order_relaxed));
    const double hand_query_age = age_seconds_from_ns(last_hand_query_time_ns_.load(std::memory_order_relaxed));
    const double arm_feedback_age = age_seconds_from_ns(last_arm_feedback_time_ns_.load(std::memory_order_relaxed));
    const double hand_feedback_age = age_seconds_from_ns(last_hand_feedback_time_ns_.load(std::memory_order_relaxed));
    const double joint_pub_age = age_seconds_from_ns(last_joint_state_publish_time_ns_.load(std::memory_order_relaxed));
    const auto last_ros_stamp_ns = last_joint_state_ros_stamp_ns_.load(std::memory_order_relaxed);

    bool use_sim_time = false;
    this->get_parameter("use_sim_time", use_sim_time);

    // RCLCPP_INFO(
    //     this->get_logger(),
    //     "[moveit_diag] arm_queries=%llu arm_feedback=%llu joint_state_pubs=%llu "
    //     "arm_query_age=%.2fs arm_feedback_age=%.2fs joint_state_age=%.2fs "
    //     "last_joint_state_stamp=%.3f subscribers=%zu use_sim_time=%s",
    //     static_cast<unsigned long long>(arm_queries),
    //     static_cast<unsigned long long>(arm_feedback),
    //     static_cast<unsigned long long>(joint_pubs),
    //     arm_query_age,
    //     arm_feedback_age,
    //     joint_pub_age,
    //     static_cast<double>(last_ros_stamp_ns) / 1e9,
    //     joint_state_pub_ ? joint_state_pub_->get_subscription_count() : 0U,
    //     use_sim_time ? "true" : "false");

    // if (arm_queries > 0 && arm_feedback == 0) {
    //     RCLCPP_WARN(this->get_logger(),
    //         "[moveit_diag] arm position queries are being sent but no arm feedback has been received yet");
    // } else if (arm_feedback_age > 1.0) {
    //     RCLCPP_WARN(this->get_logger(),
    //         "[moveit_diag] arm feedback is stale: last callback was %.2f seconds ago", arm_feedback_age);
    // }

    // if (joint_pubs == 0) {
    //     RCLCPP_WARN(this->get_logger(),
    //         "[moveit_diag] no /joint_states message has been published yet, MoveIt cannot update current state");
    // } else if (joint_pub_age > 1.0) {
    //     RCLCPP_WARN(this->get_logger(),
    //         "[moveit_diag] /joint_states publishing is stale: last publish was %.2f seconds ago", joint_pub_age);
    // }

    // if (joint_pubs > 0 && last_ros_stamp_ns == 0) {
    //     RCLCPP_WARN(this->get_logger(),
    //         "[moveit_diag] /joint_states is being published with stamp 0. Check use_sim_time and /clock");
    // }
}

void RobotNode::schedule_emergency_recovery() {
    if (!foot_) {
        RCLCPP_WARN(this->get_logger(), "Cannot schedule emergency recovery: foot module not initialized");
        return;
    }

    if (!emergency_pressed_.load(std::memory_order_acquire)) {
        RCLCPP_INFO(this->get_logger(), "Emergency release ignored: foot control is already active");
        return;
    }

    const auto deadline_ns = steady_now_ns() +
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::seconds(15)).count();
    emergency_recovery_deadline_ns_.store(deadline_ns, std::memory_order_acquire);
    emergency_recovery_pending_.store(true, std::memory_order_acquire);

    RCLCPP_INFO(this->get_logger(), "Emergency recovery scheduled in 15 seconds");
}

void RobotNode::on_emergency_recovery_timer() {
    if (!emergency_recovery_pending_.load(std::memory_order_acquire)) {
        return;
    }

    if (emergency_stop_button_pressed_.load(std::memory_order_acquire)) {
        emergency_recovery_pending_.store(false, std::memory_order_release);
        return;
    }

    if (steady_now_ns() < emergency_recovery_deadline_ns_.load(std::memory_order_acquire)) {
        return;
    }

    if (emergency_recovery_running_.exchange(true, std::memory_order_acq_rel)) {
        return;
    }

    auto reset_running = [this]() {
        emergency_recovery_running_.store(false, std::memory_order_release);
    };

    if (!emergency_recovery_pending_.load(std::memory_order_acquire) ||
        steady_now_ns() < emergency_recovery_deadline_ns_.load(std::memory_order_acquire)) {
        reset_running();
        return;
    }

    emergency_recovery_pending_.store(false, std::memory_order_release);

    if (emergency_stop_button_pressed_.load(std::memory_order_acquire)) {
        RCLCPP_WARN(this->get_logger(), "Emergency recovery aborted: stop button pressed again");
        reset_running();
        return;
    }

    if (!foot_) {
        RCLCPP_WARN(this->get_logger(), "Emergency recovery aborted: foot module not initialized");
        reset_running();
        return;
    }

    RCLCPP_INFO(this->get_logger(), "Starting asynchronous emergency recovery");

    foot_->switch_speed_mode(1);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (emergency_stop_button_pressed_.load(std::memory_order_acquire)) {
        RCLCPP_WARN(this->get_logger(), "Emergency recovery aborted after speed-mode switch");
        reset_running();
        return;
    }

    foot_->switch_servo_mode(1);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (emergency_stop_button_pressed_.load(std::memory_order_acquire)) {
        RCLCPP_WARN(this->get_logger(), "Emergency recovery aborted after servo-mode switch");
        reset_running();
        return;
    }

    enable_all_state_reporting(true);

    foot_->start_control_thread(foot_update_rate_hz_, cmd_timeout_sec_, cmd_send_epsilon_);
    emergency_recovery_pending_.store(false, std::memory_order_release);
    emergency_pressed_.store(false, std::memory_order_release);
    RCLCPP_INFO(this->get_logger(), "Emergency recovery completed; foot control thread restarted");
    reset_running();
}

void RobotNode::enable_all_state_reporting(bool enable) {
    int value = enable ? 1 : 0;
    
    if (foot_) {
        foot_->enable_foot_state_reporting(value);
    }
    if (arm_) {
        arm_->enable_arm_state_reporting(unit::LEFT_ARM, value);
        arm_->enable_arm_state_reporting(unit::RIGHT_ARM, value);
    }
    if (hand_) {
        hand_->enable_hand_state_reporting(unit::LEFT_HAND, value);
        hand_->enable_hand_state_reporting(unit::RIGHT_HAND, value);
    }
    if (battery_) {
        battery_->switch_ultrasonic(1); // 默认开启超声波
    }
    
    RCLCPP_INFO(this->get_logger(), "All modules state reporting %s", 
                enable ? "enabled" : "disabled");
}

void RobotNode::on_udp_packet(const std::vector<uint8_t>& pkt) {
	// 将整个处理过程放入线程池
    thread_pool_->add_task([this, pkt = std::move(pkt)]() {
		auto logger = this->get_logger();
		auto clock = this->get_clock();

		try {
			if (pkt.size() < 4) {
				RCLCPP_WARN_THROTTLE(
					logger, *clock, 2000,
					"Dropping short UDP packet: size=%zu",
					pkt.size());
				return;
			}

			const uint8_t channel = pkt[0];
			if (channel == unit::Timer_Upload && pkt[1] == 0x03 && pkt[2] == 0x00) {
				mcu_upgrade::Progress progress{};
				if (!mcu_upgrade::parse_progress_frame(pkt, progress)) {
					RCLCPP_WARN(logger, "丢弃校验失败的 MCU 升级进度帧");
					return;
				}
				handle_upgrade_progress_(progress);
				return;
			}
			if (channel == unit::Normal && pkt[1] == 0x03 && pkt[2] == 0x00) {
				if (mcu_upgrade::is_upgrade_ack_frame(pkt)) {
					handle_upgrade_ack_();
				} else {
					RCLCPP_WARN(logger, "丢弃校验失败的 MCU 升级写应答");
				}
				return;
			}
			ModbusFrame frame;
			const int reg_addr = udp::UdpTransport::parse_udp_raw_to_modbus_frame(pkt.data(), pkt.size(), &frame);
			if (reg_addr < 0 || !frame.buf || frame.len < 3) {
				RCLCPP_WARN_THROTTLE(
					logger, *clock, 2000,
					"Failed to parse UDP packet: channel=%s(0x%02X) size=%zu reg=%d frame_len=%zu",
					channel_name(channel), channel, pkt.size(), reg_addr, frame.len);
				return;
			}

			const uint8_t device_id = frame.buf[0];
			const uint8_t op_code = frame.buf[1];
			if (op_code != 0x03) {
				RCLCPP_DEBUG_THROTTLE(
					logger, *clock, 2000,
					"Ignoring non-read modbus response: channel=%s(0x%02X) device=0x%02X op=0x%02X reg=%d",
					channel_name(channel), channel, device_id, op_code, reg_addr);
				return;
			}

			const auto raw_value = ModbusParser::parse_modbus_response(frame);
			if (raw_value.empty()) {
				RCLCPP_WARN_THROTTLE(
					logger, *clock, 2000,
					"Parsed empty modbus payload: channel=%s(0x%02X) device=0x%02X reg=%d frame_len=%zu",
					channel_name(channel), channel, device_id, reg_addr, frame.len);
				return;
			}

			switch (channel) {
			case unit::Normal:
				if (!battery_) {
					RCLCPP_WARN_THROTTLE(
						logger, *clock, 2000,
						"Battery packet received before battery module init: device=0x%02X reg=%d",
						device_id, reg_addr);
					return;
				}
				battery_->on_modbus_read(reg_addr, device_id, raw_value);
				return;

			case unit::Chassis:
				if (is_foot_device(device_id)) {
					if (!foot_) {
						RCLCPP_WARN_THROTTLE(
							logger, *clock, 2000,
							"Foot packet received before foot module init: device=0x%02X reg=%d",
							device_id, reg_addr);
						return;
					}
					//foot_->on_modbus_read(reg_addr, device_id, raw_value);
					return;
				}

				if (is_head_device(device_id)) {
					if (!head_) {
						RCLCPP_WARN_THROTTLE(
							logger, *clock, 2000,
							"Head packet received before head module init: device=0x%02X reg=%d",
							device_id, reg_addr);
						return;
					}
					//head_->on_modbus_read(reg_addr, device_id, raw_value);
					return;
				}

				RCLCPP_WARN_THROTTLE(
					logger, *clock, 2000,
					"Unhandled chassis device: device=0x%02X reg=%d values=%zu",
					device_id, reg_addr, raw_value.size());
				return;

			case unit::Left_arm:
			case unit::Right_arm:
				/*if (is_hand_device(device_id)) {
					if (!hand_) {
						RCLCPP_WARN_THROTTLE(
							logger, *clock, 2000,
							"Hand packet received before hand module init: channel=%s device=0x%02X reg=%d",
							channel_name(channel), device_id, reg_addr);
						return;
					}
					hand_->on_modbus_read(channel, reg_addr, device_id, raw_value);
					return;
				}

				if (!is_arm_device_for_channel(channel, device_id)) {
					RCLCPP_WARN_THROTTLE(
						logger, *clock, 2000,
						"Unhandled arm device: channel=%s device=0x%02X reg=%d values=%zu",
						channel_name(channel), device_id, reg_addr, raw_value.size());
					return;
				}

				if (!arm_) {
					RCLCPP_WARN_THROTTLE(
						logger, *clock, 2000,
						"Arm packet received before arm module init: channel=%s device=0x%02X reg=%d",
						channel_name(channel), device_id, reg_addr);
					return;
				}
				arm_->on_modbus_read(channel, reg_addr, device_id, raw_value);
				return;*/

			case unit::Alarm:
			case unit::Timer_Upload:
            //  RCLCPP_INFO(this->get_logger(), "Timer_Upload case: - Channel: %d, RegAddr: 0x%04X, DeviceID: %d, DataSize: %ld",
            //          channel, reg_addr, device_id, raw_value.size());
            // 根据寄存器地址判断数据类型，调用对应的解析方法
            if (reg_addr == LEFT_ARM_MOTOR101_SERVO_STATUS) {
                // 左臂电机数据 (0x120 - 0x14F)
                //  RCLCPP_INFO(this->get_logger(), "Timer_Upload case: Left Arm - Channel: %d, RegAddr: 0x%04X, DeviceID: %d, DataSize: %ld",
                //      channel, reg_addr, device_id, raw_value.size());
                // 打印 raw_value 的值（十进制和十六进制）
                RCLCPP_DEBUG(this->get_logger(), "%s", format_register_values_hex(raw_value, "Left Arm").c_str());
                if (!arm_) {
                    RCLCPP_WARN_THROTTLE(
                        logger, *clock, 2000,
                        "Arm packet received before arm module init: channel=%s device=0x%02X reg=%d",
                        channel_name(channel), device_id, reg_addr);
                    return;
                }
                arm_->deal_upload_value(unit::LEFT_ARM, raw_value);
            } else if (reg_addr == RIGHT_ARM_MOTOR201_SERVO_STATUS) {
                // 右臂电机数据 (0x150 - 0x17F)
                //  RCLCPP_INFO(this->get_logger(), "Timer_Upload case: Right Arm - Channel: %d, RegAddr: 0x%04X, DeviceID: %d, DataSize: %ld",
                //      channel, reg_addr, device_id, raw_value.size());
                RCLCPP_DEBUG(this->get_logger(), "%s", format_register_values_hex(raw_value, "Right Arm").c_str());
                if (!arm_) {
                    RCLCPP_WARN_THROTTLE(
                        logger, *clock, 2000,
                        "Arm packet received before arm module init: channel=%s device=0x%02X reg=%d",
                        channel_name(channel), device_id, reg_addr);
                    return;
                }
                arm_->deal_upload_value(unit::RIGHT_ARM, raw_value);
            } else if (reg_addr == CHASSIS_MOTOR1_SERVO_STATUS) {
                // 底盘电机数据 (0x100 - 0x11F)和 步进电机数据
                // RCLCPP_INFO(this->get_logger(), "Timer_Upload case: Chassis and STEPPER - Channel: %d, RegAddr: 0x%04X, DeviceID: %d, DataSize: %ld",
                //     channel, reg_addr, device_id, raw_value.size());

                // 解析 raw_value 分成底盘电机和步进电机的数据
                // 底盘电机1: 0x100-0x107 (8个寄存器) - 索引 0-7
                // 底盘电机2: 0x108-0x10F (8个寄存器) - 索引 8-15
                // 步进电机3: 0x110-0x113 (4个寄存器) - 索引 16-19
                // 步进电机4: 0x114-0x117 (4个寄存器) - 索引 20-23
                // 步进电机5: 0x118-0x11B (4个寄存器) - 索引 24-27
                
                // 提取底盘电机数据 (前16个寄存器)
                std::vector<int16_t> chassis_data(raw_value.begin(), raw_value.begin() + 16);
                
                // 提取步进电机数据 (后12个寄存器)
                std::vector<int16_t> head_data(raw_value.begin() + 16, raw_value.begin() + 24);
                std::vector<int16_t> chest_data(raw_value.begin() + 24, raw_value.end());
                RCLCPP_DEBUG(this->get_logger(), "%s", format_register_values_hex(raw_value, "CHASSIS").c_str());
                if (!foot_) {
                    RCLCPP_WARN_THROTTLE(
                        logger, *clock, 2000,
                        "Foot packet received before foot module init: channel=%s device=0x%02X reg=%d",
                        channel_name(channel), device_id, reg_addr);
                    return;
                }
                // 调用 foot_->deal_upload_value 处理数据
                foot_->deal_upload_value(chassis_data);
                if (!head_) {
                    RCLCPP_WARN_THROTTLE(
                        logger, *clock, 2000,
                        "Head packet received before head module init: channel=%s device=0x%02X reg=%d",
                        channel_name(channel), device_id, reg_addr);
                    return;
                }
                // 调用 head_->deal_upload_value 处理数据
                head_->deal_upload_value(head_data);

                if (!chest_) {
                    RCLCPP_WARN_THROTTLE(
                        logger, *clock, 2000,
                        "Chest packet received before chest module init: channel=%s device=0x%02X reg=%d",
                        channel_name(channel), device_id, reg_addr);
                    return;
                }
                // 调用 chest_->deal_upload_value 处理数据
                chest_->deal_upload_value(chest_data);
            } else if (reg_addr == LEFT_HAND_ACTUAL_POS) {
                // 左手实际位置数据 (0x160 - 0x17F)
                // RCLCPP_INFO(this->get_logger(), "Timer_Upload case: Left Hand - Channel: %d, RegAddr: 0x%04X, DeviceID: %d, DataSize: %ld",
                //     channel, reg_addr, device_id, raw_value.size());
                RCLCPP_DEBUG(this->get_logger(), "%s", format_register_values_hex(raw_value, "LEFT_HAND").c_str());
                if (hand_) {
                    hand_->deal_upload_value(unit::LEFT_HAND, raw_value);
                }
            } else if (reg_addr == RIGHT_HAND_ACTUAL_POS) {
                // 右手实际位置数据 (0x180 - 0x19F)
                // RCLCPP_INFO(this->get_logger(), "Timer_Upload case: Right Hand - Channel: %d, RegAddr: 0x%04X, DeviceID: %d, DataSize: %ld",
                //     channel, reg_addr, device_id, raw_value.size());
                RCLCPP_DEBUG(this->get_logger(), "%s", format_register_values_hex(raw_value, "RIGHT_HAND").c_str());
                if (hand_) {
                    hand_->deal_upload_value(unit::RIGHT_HAND, raw_value);
                }
            } else if (reg_addr == BATTERY_VOLTAGE) {
                RCLCPP_DEBUG(this->get_logger(), "%s", format_register_values_hex(raw_value, "BATTERY").c_str());
                if (battery_) {
                    //battery_->on_modbus_read(reg_addr, device_id, raw_value);
                    battery_->deal_upload_value(raw_value);
                }
            } else if (reg_addr == SHUTDOWN_REPORT_BASE) {
                // STM32 关机前一次性推送 3 regs。
                // 本回调已在 thread_pool 工作线程中执行，直接 write+fdatasync 即可，不堵 UDP 接收。
                if (raw_value.size() < static_cast<size_t>(SHUTDOWN_REPORT_REGS)) {
                    RCLCPP_WARN(this->get_logger(),
                        "关机上报块不完整 reg=0x%04X qty=%zu（需 %d），丢弃",
                        reg_addr, raw_value.size(), SHUTDOWN_REPORT_REGS);
                    return;
                }
                handle_shutdown_report_(raw_value);
            } else if (reg_addr == BOOT_REPORT_BASE) {
                // STM32 上电后一次性推送 19 regs（0x380~0x392，复位/异常现场）。
                if (raw_value.size() < static_cast<size_t>(BOOT_REPORT_REGS)) {
                    RCLCPP_WARN(this->get_logger(),
                        "开机上报块不完整 reg=0x%04X qty=%zu（需 %d），丢弃",
                        reg_addr, raw_value.size(), BOOT_REPORT_REGS);
                    return;
                }
                handle_boot_report_(raw_value);
            } else {
                // 其他数据（告警、电池等）
                RCLCPP_DEBUG(this->get_logger(), "%s", format_register_values_hex(raw_value, "ALARM").c_str());
                if (alarm_) {
                    alarm_->on_modbus_read(reg_addr, device_id, raw_value);
                }
            }
            return;

			default:
				RCLCPP_WARN_THROTTLE(
					logger, *clock, 2000,
					"Unknown UDP channel: 0x%02X device=0x%02X reg=%d values=%zu",
					channel, device_id, reg_addr, raw_value.size());
				return;
			}
		} catch (const std::exception& e) {
			RCLCPP_ERROR_THROTTLE(
				logger, *clock, 2000,
				"Exception while handling UDP packet: %s",
				e.what());
		} catch (...) {
			RCLCPP_ERROR_THROTTLE(
				logger, *clock, 2000,
				"Unknown exception while handling UDP packet");
		}
	});
}

void RobotNode::on_unix_socket_data(const std::vector<uint8_t>& data, const sockaddr_un& client_addr) {
   RCLCPP_INFO(this->get_logger(), "RobotNode::on_unix_socket_data called with %zu bytes\n", data.size());
   if (!data.empty()) {
        std::string msg(reinterpret_cast<const char*>(data.data()), data.size());
        RCLCPP_INFO(this->get_logger(), "Unix socket message: '%s'", msg.c_str());

        if (strcmp(msg.c_str(), "front") == 0) {
            if (foot_) {
                RCLCPP_INFO(this->get_logger(), "walk front\n");
                // 调用 foot_->move 处理数据
                foot_->move(0.02, 0.0);
            }
        } else if (strcmp(msg.c_str(), "back") == 0) {
            if (foot_) {
                RCLCPP_INFO(this->get_logger(), "walk back\n");
                // 调用 foot_->move 处理数据
                foot_->move(-0.02, 0.0);
            }
        } else if (strcmp(msg.c_str(), "left") == 0) {
            if (foot_) {
                RCLCPP_INFO(this->get_logger(), "walk left\n");
                // 调用 foot_->move 处理数据
                foot_->move(0.0, 0.02);
            }
        } else if (strcmp(msg.c_str(), "right") == 0) {
            if (foot_) {
                RCLCPP_INFO(this->get_logger(), "walk right\n");
                // 调用 foot_->move 处理数据
                foot_->move(0.0, -0.02);
            }
        } else if (strcmp(msg.c_str(), "stop") == 0) {
            if (foot_) {
                RCLCPP_INFO(this->get_logger(), "walk stop\n");
                // 调用 foot_->move 处理数据
                foot_->move(0.0, 0.0);
            }
        } else if (strcmp(msg.c_str(), "hello") == 0) {

        #if 0
            // RCLCPP_INFO(this->get_logger(), "say hello\n");
            // int left_angles[] = {15, 15, 15, 30};
            std::vector<int> left_angles{15, 15, 15, -30};
            arm_->set_angles(unit::LEFT_ARM, left_angles);
            std::vector<int> right_angles{-15, -15, -15, 30};
            arm_->set_angles(unit::RIGHT_ARM, right_angles);
        #endif
		
		#if 0
	    arm_->switch_servo_mode(unit::RIGHT_ARM, 1);
	    std::printf("chong fu shi neng\n");
		arm_->welcome_wave();
		#endif
          //  hand_->welcome_pose();


        } else if (strcmp(msg.c_str(), "left_up") == 0) {
            if (arm_) {
                RCLCPP_INFO(this->get_logger(), "left up\n");
                std::vector<int> angles{15, 15, 10, -20};
                arm_->set_angles(unit::LEFT_ARM, angles);
            }
        } else if (strcmp(msg.c_str(), "right_up") == 0) {
            // int angles[] = {-15, -5, -10, 0};
            if (arm_) {
                RCLCPP_INFO(this->get_logger(), "right up\n");  
                std::vector<int> angles{-15, -5, -10, 20};
                arm_->set_angles(unit::RIGHT_ARM, angles);
            }
        } else if (strcmp(msg.c_str(), "left_down") == 0) {
            if (arm_) {
                RCLCPP_INFO(this->get_logger(), "left down\n");
                std::vector<int> angles{0, 0, 0, 0};
                arm_->set_angles(unit::LEFT_ARM, angles);
                //arm_->set_angles(unit::RIGHT_ARM, angles);
            }
        } else if (strcmp(msg.c_str(), "right_down") == 0) {
            if (arm_) {
                RCLCPP_INFO(this->get_logger(), "right down\n");
                std::vector<int> angles{0, 0, 0, 0};
                //arm_->set_angles(unit::LEFT_ARM, angles);
                arm_->set_angles(unit::RIGHT_ARM, angles);
            }
        } else if (msg.rfind("left_arm_angles ", 0) == 0) {
            // 解析命令: left_arm_angles 20 20 10 -20
            if (arm_) {
                RCLCPP_INFO(this->get_logger(), "left arm custom angles\n");
                std::istringstream iss(msg);
                std::string cmd;
                iss >> cmd;
                std::vector<int> angles;
                int value;
                while (iss >> value) {
                    angles.push_back(value);
                }
                if (angles.size() == 4) {
                    RCLCPP_INFO(this->get_logger(), "Setting left arm angles: %d %d %d %d\n", 
                                angles[0], angles[1], angles[2], angles[3]);
                    arm_->set_angles(unit::LEFT_ARM, angles);
                } else {
                    RCLCPP_WARN(this->get_logger(), "Invalid angles count: %zu, expected 4", angles.size());
                }
            }
        } else if (msg.rfind("right_arm_angles ", 0) == 0) {
            // 解析命令: right_arm_angles -20 -20 -10 20
            if (arm_) {
                RCLCPP_INFO(this->get_logger(), "right arm custom angles\n");
                std::istringstream iss(msg);
                std::string cmd;
                iss >> cmd;
                std::vector<int> angles;
                int value;
                while (iss >> value) {
                    angles.push_back(value);
                }
                if (angles.size() == 4) {
                    RCLCPP_INFO(this->get_logger(), "Setting right arm angles: %d %d %d %d\n", 
                                angles[0], angles[1], angles[2], angles[3]);
                    arm_->set_angles(unit::RIGHT_ARM, angles);
                } else {
                    RCLCPP_WARN(this->get_logger(), "Invalid angles count: %zu, expected 4", angles.size());
                }
            }
        } else if (strcmp(msg.c_str(), "look_left") == 0) {
            if (head_) {
                RCLCPP_INFO(this->get_logger(), "look left\n");
                head_->shake(unit::HEAD_LEFT);
            }
        } else if (strcmp(msg.c_str(), "look_right") == 0) {
            if (head_) {
                RCLCPP_INFO(this->get_logger(), "look right\n");
                head_->shake(unit::HEAD_RIGHT);
            }   
        } else if (strcmp(msg.c_str(), "look_up") == 0) {
            if (head_) {
                RCLCPP_INFO(this->get_logger(), "look up\n");
                head_->node(unit::HEAD_UP);
            }
        } else if (strcmp(msg.c_str(), "look_down") == 0) {
            if (head_) {
                RCLCPP_INFO(this->get_logger(), "look down\n");
                head_->node(unit::HEAD_DOWN);
            }
        } else if (strcmp(msg.c_str(), "look_front") == 0) {
            if (head_) {
                RCLCPP_INFO(this->get_logger(), "look front\n");
                head_->turn_front();
            }
        } else if (strcmp(msg.c_str(), "look_reset") == 0) {
            if (head_) {
                RCLCPP_INFO(this->get_logger(), "look reset\n");
                head_->reset();
            }
         } else if (strcmp(msg.c_str(), "node_update") == 0) {
            if (head_) {
                RCLCPP_INFO(this->get_logger(), "look node update\n");
                head_->update_head(HEAD_V_ID);
            }
         }else if (strcmp(msg.c_str(), "shake_update") == 0) {
            if (head_) {
                RCLCPP_INFO(this->get_logger(), "look shake update\n");
                head_->update_head(HEAD_H_ID);
            }
         } else if (strcmp(msg.c_str(), "id") == 0) {
            // int id = udp_adapter_->queryDevices(adapter::Chassis, 1);
            // RCLCPP_INFO(this->get_logger(), "query device id: %d", id);
        } else if (strcmp(msg.c_str(), "open") == 0) {
            if (chest_) {
                RCLCPP_INFO(this->get_logger(), "open chest\n");
                chest_->open();
            }
        } else if (strcmp(msg.c_str(), "close") == 0) {
            if (chest_) {
                RCLCPP_INFO(this->get_logger(), "close chest\n");
                chest_->close();
            }
        } else if (strcmp(msg.c_str(), "update") == 0) {
            //
        } else if (strcmp(msg.c_str(), "wifi") == 0) {
            std::string wifi_info = unit::RobotBasicInfo::query_wifi();
            RCLCPP_INFO(this->get_logger(), "WiFi info: %s", wifi_info.c_str());
        } else if (strcmp(msg.c_str(), "get_volume") == 0) {
            int volume = unit::RobotBasicInfo::query_volume();
            RCLCPP_INFO(this->get_logger(), "Current volume: %d", volume);
        } else if (strncmp(msg.c_str(), "set_volume ", 11) == 0) {
            int volume = std::stoi(msg.substr(11));
            unit::RobotBasicInfo::set_volume(volume);
            RCLCPP_INFO(this->get_logger(), "Volume set to: %d", volume);
        } else if (strcmp(msg.c_str(), "start_mapping") == 0) {
            //开始建图
            RCLCPP_INFO(this->get_logger(), "Start mapping command received");
            std::system("ros2 launch slam_control m10p_carto.launch.py record:=true");
        } else if (strcmp(msg.c_str(), "save_map") == 0) {
            //保存地图
            RCLCPP_INFO(this->get_logger(), "Save map command received");
            std::system("ros2 run nav2_map_server map_saver_cli -f myfloor");
            // ::sleep(1);
            std::this_thread::sleep_for(std::chrono::seconds(1));
            std::system("ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \"{filename:'myfloor.pbstream'}\"");
        } else if (strcmp(msg.c_str(), "positioning_mode") == 0) {
            //定位模式
            RCLCPP_INFO(this->get_logger(), "Positioning mode command received");
            std::system("ros2 launch slam_control m10p_carto.launch.py load_map:=true map_file:=mpas/myfloor");
        } else if (strcmp(msg.c_str(), "left_make_paper") == 0) {
            if (hand_) {
                RCLCPP_INFO(this->get_logger(), "left hand make paper\n");
                hand_->open_hand(unit::LEFT_HAND, 2500);
                //hand_->open_hand(unit::RIGHT_HAND, 3500);
            }
        } else if (strcmp(msg.c_str(), "right_make_paper") == 0) {
            if (hand_) {
                RCLCPP_INFO(this->get_logger(), "right hand make paper\n");
                //hand_->open_hand(unit::LEFT_HAND, 3500);
                hand_->open_hand(unit::RIGHT_HAND, 2500);
            }
        } else if (strcmp(msg.c_str(), "left_make_fist") == 0) {
            if (hand_) {
                RCLCPP_INFO(this->get_logger(), "left hand make fist\n");
                hand_->make_fist(unit::LEFT_HAND, 2500);
                //hand_->make_fist(unit::RIGHT_HAND, 3500);
            }
        } else if (strcmp(msg.c_str(), "right_make_fist") == 0) {
            if (hand_) {
                RCLCPP_INFO(this->get_logger(), "right hand make fist\n");
                //hand_->make_fist(unit::LEFT_HAND, 3500);
                hand_->make_fist(unit::RIGHT_HAND, 2500);
            }
        } else if (strcmp(msg.c_str(), "right_make_ok") == 0) {
            if (hand_) {
                RCLCPP_INFO(this->get_logger(), "right hand make ok\n");
                //hand_->make_ok(unit::LEFT_HAND, 3500);
                hand_->make_ok(unit::RIGHT_HAND, 2500);
            }
        } else if (strcmp(msg.c_str(), "left_make_ok") == 0) {
            if (hand_) {
                RCLCPP_INFO(this->get_logger(), "left hand make ok\n");
                hand_->make_ok(unit::LEFT_HAND, 2500);
                //hand_->make_ok(unit::RIGHT_HAND, 3500);
            }
        } else if (msg.rfind("right_hand_pos ", 0) == 0) {
            // 解析命令: right_hand_pos 700 700 700 700 700 1100 2000 2000 [speed]
            if (hand_) {
                RCLCPP_INFO(this->get_logger(), "right hand custom positions\n");
                std::istringstream iss(msg);
                std::string cmd;
                iss >> cmd;
                std::vector<uint16_t> positions;
                uint16_t value;
                while (iss >> value) {
                    positions.push_back(value);
                }
                // 如果没有提供速度，默认使用2500
                uint32_t speed = 2000;
                if (positions.size() == 9) {
                    speed = positions.back();
                    positions.pop_back();
                }
                if (positions.size() == 8) {
                    std::array<uint16_t, unit::HAND_JOINTS_COUNT> cached{};
                    positions.push_back(hand_->get_cached_positions(unit::RIGHT_HAND, cached)
                        ? cached[unit::RobotHand::ROTATE_WRIST]
                        : 2150);
                    RCLCPP_INFO(this->get_logger(), "right hand custom positions\n");
                    hand_->control_hand_with_positions(unit::RIGHT_HAND, positions, speed);
                } else {
                    RCLCPP_WARN(this->get_logger(), "Invalid positions count: %zu, expected 8", positions.size());
                }
            }
        } else if (msg.rfind("left_hand_pos ", 0) == 0) {
            // 解析命令: left_hand_pos 700 700 700 700 700 1100 2000 2000 [speed]
            if (hand_) {
                RCLCPP_INFO(this->get_logger(), "left hand custom positions\n");
                std::istringstream iss(msg);
                std::string cmd;
                iss >> cmd;
                std::vector<uint16_t> positions;
                uint16_t value;
                while (iss >> value) {
                    positions.push_back(value);
                }
                // 如果没有提供速度，默认使用2500
                uint32_t speed = 2000;
                if (positions.size() == 9) {
                    speed = positions.back();
                    positions.pop_back();
                }
                if (positions.size() == 8) {
                    std::array<uint16_t, unit::HAND_JOINTS_COUNT> cached{};
                    positions.push_back(hand_->get_cached_positions(unit::LEFT_HAND, cached)
                        ? cached[unit::RobotHand::ROTATE_WRIST]
                        : 2150);
                    RCLCPP_INFO(this->get_logger(), "left hand custom positions\n");
                    hand_->control_hand_with_positions(unit::LEFT_HAND, positions, speed);
                } else {
                    RCLCPP_WARN(this->get_logger(), "Invalid positions count: %zu, expected 8", positions.size());
                }
            }
        }  else if (msg.rfind("look ", 0) == 0) {
            // 解析命令: look 41300 19280 (H位置 V位置)
            if (head_) {
                RCLCPP_INFO(this->get_logger(), "set head positions\n");
                std::istringstream iss(msg);
                std::string cmd;
                iss >> cmd;
                std::vector<int> positions;
                int value;
                while (iss >> value) {
                    positions.push_back(value);
                }

                if (positions.size() >= 2) {
                    int h_pos = positions[0];
                    int v_pos = positions[1];
                    RCLCPP_INFO(this->get_logger(), "set head position: H=%d, V=%d\n", h_pos, v_pos);
                    head_->set_head_position(HEAD_H_ID, h_pos);
                    head_->set_head_position(HEAD_V_ID, v_pos);
                } else {
                    RCLCPP_WARN(this->get_logger(), "Invalid positions count: %zu, expected 2 (H_pos V_pos)", positions.size());
                }
            }
        } else if (strcmp(msg.c_str(), "query_battery") == 0) {
            if (battery_) {
                RCLCPP_INFO(this->get_logger(), "query battery\n");
                battery_->query_battery_SOC();
            }
        } else if (strcmp(msg.c_str(), "us_on") == 0) {
            if (battery_) {
                RCLCPP_INFO(this->get_logger(), "us on\n");
                battery_->switch_ultrasonic(1);
            }
        } else if (strcmp(msg.c_str(), "us_off") == 0) {
            if (battery_) {
                RCLCPP_INFO(this->get_logger(), "us off\n");
                battery_->switch_ultrasonic(0);
            }
        } else if (strcmp(msg.c_str(), "head_pos") == 0) {
            if (head_) {
                RCLCPP_INFO(this->get_logger(), "query head position\n");
                head_->query_head_current_position(HEAD_H_ID);
                head_->query_head_current_position(HEAD_V_ID);
            }
        } else if (strcmp(msg.c_str(), "head_max") == 0) {
            if (head_) {
                RCLCPP_INFO(this->get_logger(), "query head max position\n");
                head_->query_head_max_position(HEAD_H_ID);
                head_->query_head_max_position(HEAD_V_ID);
            }
        } else if (strcmp(msg.c_str(), "reset_system") == 0) {
            if (battery_) {
                RCLCPP_INFO(this->get_logger(), "reset system\n");
                battery_->reset_system();
            }
        } else if (strcmp(msg.c_str(), "restart_mcu") == 0) {
            if (battery_) {
                RCLCPP_INFO(this->get_logger(), "restart mcu\n");
                battery_->restart_mcu();
            }
        } else if (strcmp(msg.c_str(), "welcome") == 0) 
        {
            if (arm_) {
                RCLCPP_INFO(this->get_logger(), "welcome wave\n");
                arm_->welcome_wave();
            }
            if (hand_) {
                RCLCPP_INFO(this->get_logger(), "welcome pose\n");
                hand_->welcome_pose();
            }
        } else if (strcmp(msg.c_str(), "arm_servo_left") == 0) {
            if (arm_) {
                RCLCPP_INFO(this->get_logger(), "arm servo left\n");
                arm_->switch_servo_mode(unit::LEFT_ARM, 1);
                //arm_->switch_servo_mode(unit::RIGHT_ARM, 1);
            }
        } else if (strcmp(msg.c_str(), "arm_servo_right") == 0) {
            if (arm_) {
                RCLCPP_INFO(this->get_logger(), "arm servo right\n");
                //arm_->switch_servo_mode(unit::LEFT_ARM, 1);
                arm_->switch_servo_mode(unit::RIGHT_ARM, 1);
            }
        } else if (strcmp(msg.c_str(), "foot_servo") == 0) {
            if (foot_) {
                RCLCPP_INFO(this->get_logger(), "foot servo\n");
                foot_->switch_speed_mode(1);
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                foot_->switch_servo_mode(1);
            }
        } else if (strcmp(msg.c_str(), "close_auto_reporting") == 0) {
            enable_all_state_reporting(false);
        } else if (strcmp(msg.c_str(), "open_auto_reporting") == 0) {
            enable_all_state_reporting(true);
        } else {
            RCLCPP_WARN(this->get_logger(), "Unknown command: '%s'", msg.c_str());
        }
    } else {
        RCLCPP_WARN(this->get_logger(), "Received empty message from Unix socket");
    }
}


// ---------------------------------------------------------------------------
// STM32 关机上报（0xFD 0x00A0 起 3 regs；关机前一次性推送，非周期状态）
//   on_udp_packet 的解析已跑在 thread_pool 工作线程上，故这里直接
//   append 落盘(fdatasync) + 发 topic，不再单独起 worker 线程。
//   文本格式（与 7dof 新项目一致）: "A0:0002 A1:0000 A2:0000"
// ---------------------------------------------------------------------------
namespace {
// 逐级创建父目录（老工程未启用 C++17，不能用 std::filesystem；EEXIST 视为正常）
void ensure_parent_dir(const std::string& path)
{
    size_t pos = 0;
    while ((pos = path.find('/', pos + 1)) != std::string::npos) {
        if (pos > 1) {
            ::mkdir(path.substr(0, pos).c_str(), 0755);  // errno==EEXIST 可忽略
        }
    }
}

// 高低 16 位（各自大端）拼成无符号 32 位，仅用于打印。
uint32_t join_u32(int16_t hi, int16_t lo)
{
    return (static_cast<uint32_t>(static_cast<uint16_t>(hi)) << 16) |
           static_cast<uint32_t>(static_cast<uint16_t>(lo));
}

std::string format_boot_text(const std::vector<int16_t>& values)
{
    std::ostringstream oss;
    for (int i = 0; i < BOOT_REPORT_REGS; ++i) {
        char item[16];
        std::snprintf(item, sizeof(item), "%s%03X:%04X", i == 0 ? "" : " ",
                      static_cast<unsigned>(BOOT_REPORT_BASE + i),
                      static_cast<unsigned>(static_cast<uint16_t>(values[static_cast<size_t>(i)])));
        oss << item;
    }
    return oss.str();
}

std::string format_boot_summary(const std::vector<int16_t>& values)
{
    const unsigned head = static_cast<uint16_t>(values[0]);
    char text[256];
    std::snprintf(text, sizeof(text),
                  "reason=0x%02X flags=0x%02X pc=0x%08X lr=0x%08X "
                  "cfsr=0x%08X hfsr=0x%08X mmfar=0x%08X bfar=0x%08X "
                  "miss=0x%08X boot=%u exc=%u",
                  head & 0xFFu, (head >> 8) & 0xFFu,
                  static_cast<unsigned>(join_u32(values[1], values[2])),
                  static_cast<unsigned>(join_u32(values[3], values[4])),
                  static_cast<unsigned>(join_u32(values[5], values[6])),
                  static_cast<unsigned>(join_u32(values[7], values[8])),
                  static_cast<unsigned>(join_u32(values[9], values[10])),
                  static_cast<unsigned>(join_u32(values[11], values[12])),
                  static_cast<unsigned>(join_u32(values[13], values[14])),
                  static_cast<unsigned>(join_u32(values[15], values[16])),
                  static_cast<unsigned>(join_u32(values[17], values[18])));
    return std::string(text);
}
}  // namespace

void RobotNode::append_power_log_(const std::string& tag, const std::string& text)
{
    // 本地时间戳 + 事件标签 + 原文，O_APPEND 一行一条。
    ensure_parent_dir(power_log_path_);

    const auto now_t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    std::tm tmv{};
    localtime_r(&now_t, &tmv);
    char ts[24];
    std::strftime(ts, sizeof(ts), "%Y-%m-%d %H:%M:%S", &tmv);

    std::ostringstream oss;
    oss << '[' << ts << "] " << tag << ": " << text << '\n';
    const std::string line = oss.str();

    const int fd = ::open(power_log_path_.c_str(),
                          O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
    if (fd >= 0) {
        const ssize_t written = ::write(fd, line.data(), line.size());
        ::fdatasync(fd);
        ::close(fd);
        if (written != static_cast<ssize_t>(line.size())) {
            RCLCPP_ERROR(this->get_logger(),
                         "开关机上报落盘写入不完整 %s（%zd/%zu）",
                         power_log_path_.c_str(), written, line.size());
        }
    } else {
        RCLCPP_ERROR(this->get_logger(), "开关机上报落盘失败 open(%s): %s",
                     power_log_path_.c_str(), std::strerror(errno));
    }
}

void RobotNode::handle_shutdown_report_(const std::vector<int16_t>& raw_value)
{
    auto to_u16 = [](int16_t v) { return static_cast<uint16_t>(v); };

    char text[48];
    std::snprintf(text, sizeof(text), "A0:%04X A1:%04X A2:%04X",
                  to_u16(raw_value[0]), to_u16(raw_value[1]), to_u16(raw_value[2]));

    // ① 先落盘（掉电追查主通道）
    append_power_log_("STM32 关机上报", text);

    // ② 再发 topic（纯文本，echo/grep 可读；订阅方正则 A0:([0-9A-F]{4}) 即可解析）
    std_msgs::msg::String msg;
    msg.data = text;
    shutdown_info_pub_->publish(msg);

    RCLCPP_WARN(this->get_logger(),
                "收到 STM32 关机上报: %s（A0=掉电重启次数=%u；A1/A2 含义待固件定义）",
                text, static_cast<unsigned>(to_u16(raw_value[0])));
}

void RobotNode::handle_boot_report_(const std::vector<int16_t>& raw_value)
{
    const std::string text = format_boot_text(raw_value);
    const std::string summary = format_boot_summary(raw_value);

    append_power_log_("STM32 开机上报", text);

    std_msgs::msg::String msg;
    msg.data = text;
    boot_info_pub_->publish(msg);

    RCLCPP_WARN(this->get_logger(), "收到 STM32 开机上报: %s", summary.c_str());
    RCLCPP_INFO(this->get_logger(), "开机上报原文: %s", text.c_str());
}

void RobotNode::log_last_power_records_()
{
    constexpr size_t kTailLines = 5;

    std::ifstream ifs(power_log_path_);
    if (!ifs.is_open()) {
        RCLCPP_INFO(this->get_logger(), "无历史开关机上报记录（%s 尚不存在）",
                    power_log_path_.c_str());
        return;
    }
    std::vector<std::string> lines;
    for (std::string line; std::getline(ifs, line);) {
        if (!line.empty()) {
            lines.push_back(std::move(line));
        }
    }
    if (lines.empty()) {
        RCLCPP_INFO(this->get_logger(), "开关机上报记录文件为空（%s）",
                    power_log_path_.c_str());
        return;
    }

    const size_t begin = lines.size() > kTailLines ? lines.size() - kTailLines : 0;
    RCLCPP_WARN(this->get_logger(), "最近开关机上报记录（末 %zu 条，%s）:",
                lines.size() - begin, power_log_path_.c_str());
    for (size_t i = begin; i < lines.size(); ++i) {
        RCLCPP_WARN(this->get_logger(), "  %s", lines[i].c_str());
    }
}
