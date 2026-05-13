#pragma once

#include "robot_unit/common.hpp"

#include <cstdint>
#include <functional>
#include <mutex>
#include <vector>
#include <thread>
#include <atomic>
#include <chrono>

namespace unit {

class RobotFoot : IRobotUnit {
public:
    using IRobotUnit::IRobotUnit;

    struct MotorSpeedData {
        int16_t left_rpm = 0;
        int16_t right_rpm = 0;
        std::chrono::steady_clock::time_point left_timestamp{};
        std::chrono::steady_clock::time_point right_timestamp{};
        bool left_valid{false};
        bool right_valid{false};
        void reset();
        bool both_updated() const;
        bool is_expired(int max_age_ms = 500) const;
    };

    struct FootState {
        int32_t positions[2] = {0};
        int16_t speeds[2] = {0};
        int16_t servo_states[2] = {0};
        //int16_t temperatures[2] = {0};
        int16_t run_states[2] = {0};
        int16_t error_codes[2] = {0}; 
        uint8_t update_flags[2] = {0};

        void reset() {
            for (size_t i = 0; i < 2; ++i) {
                // positions[i] = 0;
                // speeds[i] = 0;
                // servo_states[i] = 0;
                // //temperatures[i] = 0;
                // run_states[i] = 0;
                // error_codes[i] = 0;
                update_flags[i] = 0;
            }
        }   

        bool complete() const {
            for (size_t i = 0; i < 2; ++i) {
                if ((update_flags[i] & 0x1F) != 0x1F) return false;
            }
            return true;
        }
    };

    explicit RobotFoot(std::shared_ptr<udp::UdpTransport> udp_transport)
        : IRobotUnit(udp_transport),
          ctrl_thread_running_(false),
          v_cmd_current_(0.0f),
          w_cmd_current_(0.0f),
          last_v_(0.0f),
          last_w_(0.0f),
          last_sent_v_(0.0f),
          last_sent_w_(0.0f),
          first_send_(true){}
    ~RobotFoot() {
        stop_control_thread();
    }

    using FootStateCallback =  std::function<void(const FootState&)>;
    void set_foot_state_callback(FootStateCallback cb) { foot_state_cb_ = std::move(cb); }

    void init(const FootKinematicsConfig& cfg);

    //启动/停止控制线程
    void start_control_thread(double update_rate_hz = 50.0,
                              double cmd_timeout_sec = 2.0,
                              double cmd_send_epsilon = 1e-4);
    void stop_control_thread();
    //设置目标速度
    void set_target_velocity(float v_mps, float w_radps);
    void move(float v_mps, float w_radps);

    // 底盘控制命令 modbus 帧
    void switch_speed_mode(int on_off);
    void switch_servo_mode(int on_off);

    // 打开底盘寄存器数据自动上报
    void enable_foot_state_reporting(int on_off);

    VW rpmToVW(int left_rpm, int right_rpm) const noexcept;
    WheelRPM driveVW(float v_mps, float w_radps) const noexcept;

    // 查询状态
    void query_foot_state();
    void begin_query_round();
    void query_motor_speed();
    void query_motor_position();
    void query_motor_temperature();
    void query_motor_servo_state();
    void query_motor_run_state();
    void query_motor_error_code();

    // void query_foot_joint_state();
    
    
    void on_modbus_read(uint16_t reg, uint8_t dev_id, const std::vector<int16_t>& raw_val);
    void set_speed_data_callback(std::function<void(const MotorSpeedData&)> callback);
    
    // 批量处理底盘和步进电机的寄存器数据
    void deal_upload_value(const std::vector<int16_t>& raw_val);


    const FootKinematicsConfig& config() const noexcept { return cfg_; }
    inline float get_wheel_radius() const { return cfg_.wheel_diameter_m * 0.5f; }

    MotorSpeedData get_motor_speed_data() const;
    bool are_both_motors_updated() const;
    void reset_motor_data();
private:
    void update_motor_speed_data(int motor_id, int16_t rpm);
    
    // 控制线程主循环
    void control_loop();

    // 平滑控制逻辑
    void smooth_control_step(double dt_sec);

    // 实际发送速度命令
    void send_velocity_command(float v_mps, float w_radps);

private:
    FootKinematicsConfig cfg_{};
    FootState foot_state_;
    FootStateCallback foot_state_cb_;
    mutable std::mutex foot_state_mutex_;
private:
    // 速度反馈数据
    MotorSpeedData motor_speed_data_;
    mutable std::mutex speed_data_mutex_;
    std::function<void(const MotorSpeedData&)> speed_data_callback_;
private:
    // 速度控制相关变量
    //控制线程
    std::thread ctrl_thread_;
    std::atomic<bool> ctrl_thread_running_;
    mutable std::mutex cmd_mutex_;
    // 控制参数
    double update_rate_hz_{50.0};
    double cmd_timeout_sec_{2.0};
    double cmd_send_epsilon_{1e-4};
    // 速度状态变量
    float v_cmd_current_;   // 当前目标速度
    float w_cmd_current_;   
    float last_v_;          // 上一次平滑后的速度
    float last_w_;
    float last_sent_v_;    // 上一次实际发送的速度
    float last_sent_w_;
    bool first_send_;
    std::chrono::steady_clock::time_point last_cmd_time_;
    std::chrono::steady_clock::time_point last_update_time_;

    // 伺服使能防抖动计数器
    static constexpr int SERVO_REENABLE_THRESHOLD = 100;  // 首次后每50次才使能一次
    int servo_disable_counter_ = 0;  // 失能计数器
    bool servo_first_disable_ = true;  // 首次失能标志
};

} // namespace unit
