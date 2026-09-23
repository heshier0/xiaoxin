#include "robot_unit/robot_foot.hpp"
#include "modbus.h"
#include "common.hpp"
#include "robot_foot.hpp"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"

namespace unit {

namespace {
constexpr double kPi = 3.14159265358979323846;
}

void RobotFoot::init(const FootKinematicsConfig& cfg) {
    cfg_ = cfg;
    if (cfg_.encoder_counts_per_motor_rev <= 1.0) {
        std::printf("Invalid encoder_counts_per_motor_rev=%.3f, fallback to 65536\n",
                    cfg_.encoder_counts_per_motor_rev);
        cfg_.encoder_counts_per_motor_rev = 65536.0;
    }
    std::printf(
        "RobotFoot kinematics: wheel_diameter=%.4fm wheel_base=%.4fm "
        "gear_ratio=%.4f encoder_counts_per_motor_rev=%.3f\n",
        cfg_.wheel_diameter_m, cfg_.wheel_base_m, cfg_.gear_ratio,
        cfg_.encoder_counts_per_motor_rev);
}

void RobotFoot::MotorSpeedData::reset() {
    left_rpm = right_rpm = 0;
    left_valid = right_valid = false;
    left_timestamp = right_timestamp = {};
}

bool RobotFoot::MotorSpeedData::both_updated() const {
    return left_valid && right_valid;
}

bool RobotFoot::MotorSpeedData::is_expired(int max_age_ms) const {
    auto now = std::chrono::steady_clock::now();
    auto max_age = std::chrono::milliseconds(max_age_ms);
    return (left_valid && (now - left_timestamp) > max_age) ||
        (right_valid && (now - right_timestamp) > max_age);
}

void RobotFoot::start_control_thread(double update_rate_hz,
                                    double cmd_timeout_sec,
                                    double cmd_send_epsilon) {
    if (ctrl_thread_running_) {
        std::printf("Control thread already running\n");
        return;
    }

    update_rate_hz_ = update_rate_hz;
    cmd_timeout_sec_ = cmd_timeout_sec;
    cmd_send_epsilon_ = cmd_send_epsilon;

    // 初始化时间戳
    auto now = std::chrono::steady_clock::now();
    last_update_time_ = now;
    last_cmd_time_ = now;

    // 启动线程
    ctrl_thread_running_ = true;
    ctrl_thread_ = std::thread(&RobotFoot::control_loop, this);

    std::printf("RobotFoot control thread started at %.1f Hz\n", update_rate_hz_);
}

void RobotFoot::stop_control_thread() {
    if (!ctrl_thread_running_) {
        return;
    }

    ctrl_thread_running_ = false;
    if (ctrl_thread_.joinable()) {
        ctrl_thread_.join();
    }

    send_velocity_command(0.0f, 0.0f); // 停止运动
    std::printf("RobotFoot control thread stopped\n");
}

void RobotFoot::set_target_velocity(float v_mps, float w_radps) {
    std::lock_guard<std::mutex> lock(cmd_mutex_);

    //限幅
    v_cmd_current_ = std::clamp(v_mps, -cfg_.max_v, cfg_.max_v);
    w_cmd_current_ = std::clamp(w_radps, -cfg_.max_w, cfg_.max_w);

    //更新命令时间戳
    last_cmd_time_ = std::chrono::steady_clock::now();
}

void RobotFoot::control_loop() {
    const auto period = std::chrono::duration<double>(1.0 / update_rate_hz_);
    auto next_wake = std::chrono::steady_clock::now();

    while (ctrl_thread_running_) {
        auto now = std::chrono::steady_clock::now();
        auto dt = std::chrono::duration<double>(now - last_update_time_).count();

        if (dt > 0.0) {
            smooth_control_step(dt);
            last_update_time_ = now;
        } else {
            std::printf("No new command, skipping update\n");
            continue;
        }

        //定时唤醒
        next_wake += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
        std::this_thread::sleep_until(next_wake);
    }
}

void RobotFoot::smooth_control_step(double dt_sec) {
    //获取当前命令(带超时检查) 
    float v_goal = 0.0f;
    float w_goal = 0.0f;

    {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        auto now = std::chrono::steady_clock::now();
        auto since_cmd = std::chrono::duration<double>(now - last_cmd_time_).count();

        if (since_cmd <= cmd_timeout_sec_) {
            v_goal = v_cmd_current_;
            w_goal = w_cmd_current_;
        } else {
            //超时，清除当前命令
            v_cmd_current_ = 0.0f;
            w_cmd_current_ = 0.0f;
        }
    }

    //平滑计算：从当前的速度向目标速度过度
    float v_target = last_v_;
    float w_target = last_w_;

    if (dt_sec > 0.0f) {
        float dv = v_goal - last_v_;
        float dw = w_goal - last_w_;

        // 根据加速还是减速选择不同的限制值
        // dv > 0: 加速（向前），dv < 0: 减速（向后）
        float max_dv, max_dw;
        if (dv * last_v_ > 0 || (std::fabs(last_v_) < 0.001f && std::fabs(v_goal) > std::fabs(last_v_))) {
            // 加速过程：使用较小的加速度
            max_dv = cfg_.max_a * static_cast<float>(dt_sec);
        } else {
            // 减速过程：使用较大的减速度
            max_dv = cfg_.max_decel * static_cast<float>(dt_sec);
        }
        
        if (dw * last_w_ > 0 || (std::fabs(last_w_) < 0.001f && std::fabs(w_goal) > std::fabs(last_w_))) {
            // 加速旋转：使用较小的角加速度
            max_dw = cfg_.max_alpha * static_cast<float>(dt_sec);
        } else {
            // 减速旋转：使用较大的角减速度
            max_dw = cfg_.max_alpha_decel * static_cast<float>(dt_sec);
        }

        dv = std::clamp(dv, -max_dv, max_dv);
        dw = std::clamp(dw, -max_dw, max_dw);

        v_target = last_v_ + dv;
        w_target = last_w_ + dw;
    }

    //速度限幅
    v_target = std::clamp(v_target, -cfg_.max_v, cfg_.max_v);
    w_target = std::clamp(w_target, -cfg_.max_w, cfg_.max_w);

    //死区处理
    if (std::fabs(v_target) < cmd_send_epsilon_) v_target = 0.0f;
    if (std::fabs(w_target) < cmd_send_epsilon_) w_target = 0.0f;

    //判断是否需要发送
    bool changed = (std::fabs(v_target - last_sent_v_) > cmd_send_epsilon_) ||
                   (std::fabs(w_target - last_sent_w_) > cmd_send_epsilon_);
    bool target_is_zero = (std::fabs(v_target) < cmd_send_epsilon_) && 
                          (std::fabs(w_target) < cmd_send_epsilon_);
    
    //运动状态下每个周期都发，静止状态下只有变化时发一次
    bool should_send =  target_is_zero ? (first_send_ || changed) : true;

    if (should_send) {
        send_velocity_command(v_target, w_target);
        last_sent_v_ = v_target;
        last_sent_w_ = w_target;
        last_v_ = v_target;
        last_w_ = w_target;
        first_send_ = false;

        //测试输出
        // if (std::fabs(v_target) > 0.0f || std::fabs(w_target) > 0.0f) {
        //     std::printf("RobotFoot smooth control: v_goal=%.3f w_goal=%.3f => v_tgt=%.3f w_tgt=%.3f (dt=%.3fs)\n",
        //                 v_goal, w_goal, v_target, w_target, dt_sec);
        //     printf_with_timestamp("RobotFoot smooth control: v_goal=%.3f w_goal=%.3f => v_tgt=%.3f w_tgt=%.3f (dt=%.3fs)\n",
        //                          v_goal, w_goal, v_target, w_target, dt_sec);
        // }

        //查询电机速度反馈
        //query_motor_speed();
    }
}

void RobotFoot::send_velocity_command(float v_mps, float w_radps) {
    if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when send velocity commad\n");
        return;
    }

    RCLCPP_DEBUG(rclcpp::get_logger("robot_foot"),
        "RobotFoot send velocity command: v_mps=%.3f w_radps=%.3f", 
        v_mps, w_radps);

    WheelRPM rpm = driveVW(v_mps, w_radps);

    int16_t target_speed[2] = { 
            static_cast<int16_t>(rpm.right_rpm), 
            static_cast<int16_t>(rpm.left_rpm) 
    };

    for (int i = 0; i < 2; ++i) {
        udp::frame_t udp_frame;
        auto motor = ModbusBuilder::build_motor_speed_frame(i + 1, target_speed[i]);
        //print_hex(motor.buf.get(), motor.len);
        udp::UdpTransport::pack_udp_frame(Chassis, motor.buf.get(), motor.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // Raw UDP logging is available through UdpTransport when explicitly enabled.
    }
}

void RobotFoot::switch_speed_mode(int on_off) {
    if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when switch speed mode\n");
        return;
    }

    for (int i = 0; i < 2; ++i) {
        udp::frame_t udp_frame;
        auto motor = ModbusBuilder::build_motor_speed_mode_frame(i + 1, on_off);
        // print_hex(motor.buf.get(), motor.len);
        udp::UdpTransport::pack_udp_frame(Chassis, motor.buf.get(), motor.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);
    }
}

void RobotFoot::switch_servo_mode(int on_off) {
    if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when switch servo mode\n");
        return;
    }
    for (int i = 0; i < 2; ++i) {
        udp::frame_t udp_frame;
        auto motor = ModbusBuilder::build_motor_servo_frame(i + 1, on_off);
        //print_hex(motor.buf.get(), motor.len);
        udp::UdpTransport::pack_udp_frame(Chassis, motor.buf.get(), motor.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        //print_hex(udp_frame.buf.get(), udp_frame.len);
    }

    return;
}

// 打开底盘寄存器数据自动上报
void RobotFoot::enable_foot_state_reporting(int on_off) {
    if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when enable foot state reporting\n");
        return;
    }
    std::printf("[RobotFoot]:try to switch foot state reporting on\n");
    udp::frame_t udp_frame;
    auto motor = ModbusBuilder::build_motor_state_reporting_frame(1, CHASSIS_MOTOR_PUSH_ENABLE, on_off);
    print_hex(motor.buf.get(), motor.len);
    udp::UdpTransport::pack_udp_frame(Normal, motor.buf.get(), motor.len, udp_frame);
    udp_transport_->send_udp_frame(udp_frame, 1);
    print_hex(udp_frame.buf.get(), udp_frame.len);
    /*for (int i = 0; i < 2; ++i) {
        udp::frame_t udp_frame;
        auto motor = ModbusBuilder::build_motor_state_reporting_frame(i + 1, CHASSIS_MOTOR_PUSH_ENABLE, on_off);
        print_hex(motor.buf.get(), motor.len);
        udp::UdpTransport::pack_udp_frame(Normal, motor.buf.get(), motor.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        print_hex(udp_frame.buf.get(), udp_frame.len);
    }*/
}



void RobotFoot::begin_query_round() {
    std::lock_guard<std::mutex> lock(foot_state_mutex_);
    foot_state_.reset();
}

void RobotFoot::query_foot_state() {
    begin_query_round();
    query_motor_speed();
    query_motor_position();
    query_motor_temperature();
    query_motor_servo_state();
    query_motor_run_state();
    query_motor_error_code();
}

void RobotFoot::query_motor_speed() {
    if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when query motor speed\n");
        return;
    }
    for (int i = 0; i < 2; ++i) {
        udp::frame_t udp_frame;
        auto motor = ModbusBuilder::build_motor_speed_value_frame(i + 1);
        //print_hex(motor.buf.get(), motor.len);
        udp::UdpTransport::pack_udp_frame(Chassis, motor.buf.get(), motor.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        //print_hex(udp_frame.buf.get(), udp_frame.len);
    }

    return;
}

void RobotFoot::query_motor_position() {
    if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when query motor position\n");
        return;
    }
    for (int i = 0; i < 2; ++i) {
        udp::frame_t udp_frame;
        auto motor = ModbusBuilder::build_motor_position_value_frame(i + 1);
        //print_hex(motor.buf.get(), motor.len);
        udp::UdpTransport::pack_udp_frame(Chassis, motor.buf.get(), motor.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        //print_hex(udp_frame.buf.get(), udp_frame.len);
    }

    return;
}

void RobotFoot::query_motor_temperature() {
    if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when query motor temperature\n");
        return;
    }
    for (int i = 0; i < 2; ++i) {
        udp::frame_t udp_frame;
        auto motor = ModbusBuilder::build_motor_temperature_frame(i + 1);
        //print_hex(motor.buf.get(), motor.len);
        udp::UdpTransport::pack_udp_frame(Chassis, motor.buf.get(), motor.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        //print_hex(udp_frame.buf.get(), udp_frame.len);
    }

    return;
}

void RobotFoot::query_motor_servo_state() {
    if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when query motor servo state\n");
        return;
    }
    for (int i = 0; i < 2; ++i) {
        udp::frame_t udp_frame;
        auto motor = ModbusBuilder::build_motor_servo_state_frame(i + 1);
        //print_hex(motor.buf.get(), motor.len);
        udp::UdpTransport::pack_udp_frame(Chassis, motor.buf.get(), motor.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        //print_hex(udp_frame.buf.get(), udp_frame.len);
    }

    return;
}

void RobotFoot::query_motor_run_state() {
    if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when query motor run state\n");
        return;
    }
    for (int i = 0; i < 2; ++i) {
        udp::frame_t udp_frame;
        auto motor = ModbusBuilder::build_motor_run_state_frame(i + 1);
        //print_hex(motor.buf.get(), motor.len);
        udp::UdpTransport::pack_udp_frame(Chassis, motor.buf.get(), motor.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        //print_hex(udp_frame.buf.get(), udp_frame.len);
    }

    return;
}

void RobotFoot::query_motor_error_code() {
    if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when query motor error code\n");
        return;
    }
    for (int i = 0; i < 2; ++i) {
        udp::frame_t udp_frame;
        auto motor = ModbusBuilder::build_motor_error_code_frame(i + 1);
        //print_hex(motor.buf.get(), motor.len);
        udp::UdpTransport::pack_udp_frame(Chassis, motor.buf.get(), motor.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        //print_hex(udp_frame.buf.get(), udp_frame.len);
    }

    return;
}

void RobotFoot::move(const float v_mps, const float w_radps) {
    //直接发送，不经过平滑处理
    send_velocity_command(v_mps, w_radps);
}

unit::WheelRPM RobotFoot::driveVW(float v_mps, float w_radps) const noexcept {
    unit::WheelRPM rpm{};

    // (v, w) -> 左右轮线速度（m/s）
    const float half_base = 0.5f * cfg_.wheel_base_m;
    float vL_mps = v_mps - half_base * w_radps;
    float vR_mps = v_mps + half_base * w_radps;

    // 线速度 -> 角速度(rad/s)
    auto v_to_w_radps = [this](float v) noexcept {
        float r = get_wheel_radius();
        return (r > 0.0f) ? (v / r) : 0.0f;
    };
    float wL_radps = v_to_w_radps(vL_mps);
    float wR_radps = v_to_w_radps(vR_mps);

    // 角速度 -> 轮转度 (rpm)
    constexpr float PI = 3.14159265358979323846f;
    auto radps_to_rpm = [](float radps) noexcept {
        return radps * (60.0f / (2.0f * PI));
    };
    float wheel_rpmL = radps_to_rpm(wL_radps);
    float wheel_rpmR = radps_to_rpm(wR_radps);

    // 轮转速 -> 电机转速 (rpm)
    float motor_rpmL = wheel_rpmL * cfg_.gear_ratio;
    float motor_rpmR = wheel_rpmR * cfg_.gear_ratio;
    rpm.left_rpm = -static_cast<int>(motor_rpmL);
    rpm.right_rpm = static_cast<int>(motor_rpmR); // 取反

    // 限幅
    const int limit = static_cast<int>(std::lround(cfg_.motor_rpm_limit));
    if (limit > 0) {
        if (rpm.left_rpm > limit) rpm.left_rpm = limit;
        if (rpm.left_rpm < -limit) rpm.left_rpm = -limit;
        if (rpm.right_rpm > limit) rpm.right_rpm = limit;
        if (rpm.right_rpm < -limit) rpm.right_rpm = -limit;
    }
    
    return rpm;
}
unit::VW RobotFoot::rpmToVW(int left_rpm, int right_rpm) const noexcept {
    unit::VW vw{};
    constexpr float PI = 3.14159265358979323846f;

    //电机转速(rpm) -> 轮转速(rpm) -> 轮角速度(rad/s)
    float motor_rpmL = static_cast<float>(left_rpm);
    float motor_rpmR = -static_cast<float>(right_rpm); 

    float wheel_rpmL = motor_rpmL / cfg_.gear_ratio;
    float wheel_rpmR = motor_rpmR / cfg_.gear_ratio;

    float wL_radps = wheel_rpmL * (2.0f * PI / 60.0f);
    float wR_radps = wheel_rpmR * (2.0f * PI / 60.0f);

    // 轮角速度 -> 轮线速度(m/s)
    float vL_mps = wL_radps * get_wheel_radius();
    float vR_mps = wR_radps * get_wheel_radius();

    // 差速解
    vw.v_mps   = 0.5f * (vL_mps + vR_mps);
    vw.w_radps = (vL_mps - vR_mps) / cfg_.wheel_base_m;

    return vw;
}

// 批量处理底盘电机的寄存器数据
void RobotFoot::deal_upload_value(const std::vector<int16_t>& raw_val) {
    if (raw_val.size() < 16) { // 16个寄存器 = 32字节
        return;
    }

    std::lock_guard<std::mutex> lock(foot_state_mutex_);
    FootState *foot_state = &foot_state_;

    //reset();          // 先清零 updated_fields 由于单片机上传的数据不稳定 先不reset

    bool servo_disabled1 = false;
    bool servo_disabled2 = false;
    
    // 底盘电机1 (0x100-0x107) - 索引 0-7
    int motor1_start = 0;
    foot_state->servo_states[1] = raw_val[motor1_start]; // 0x100
    servo_disabled1 = (raw_val[motor1_start] == 0);
    foot_state->update_flags[1] |= 0x01;
    
    foot_state->error_codes[1] = raw_val[motor1_start + 1]; // 0x101
    foot_state->update_flags[1] |= 0x02;
    
    foot_state->run_states[1] = raw_val[motor1_start + 2]; // 0x102
    foot_state->update_flags[1] |= 0x04;
    
    int16_t speed1 = raw_val[motor1_start + 3]; // 0x103
    update_motor_speed_data(1, speed1);
    foot_state->speeds[1] = speed1;
    foot_state->update_flags[1] |= 0x08;
    
    // 编码器位置 (0x104-0x107)。MCU 上报的是有符号 64 位累计计数。
    // 这里必须显式按 uint32_t 拼接高/低 32 位；直接把负的 int32_t
    // 参与 uint64_t OR 会发生符号扩展，且旧代码左轮最终只使用了 low 32 位，
    // 会在低 32 位翻转时表现成单边 encoder jump。
    const uint32_t encoder1_low =
        (static_cast<uint32_t>(static_cast<uint16_t>(raw_val[motor1_start + 4])) << 16) |
        static_cast<uint16_t>(raw_val[motor1_start + 5]);
    const uint32_t encoder1_high =
        (static_cast<uint32_t>(static_cast<uint16_t>(raw_val[motor1_start + 6])) << 16) |
        static_cast<uint16_t>(raw_val[motor1_start + 7]);
    const uint64_t encoder1_bits =
        (static_cast<uint64_t>(encoder1_high) << 32) |
        static_cast<uint64_t>(encoder1_low);
    const int64_t encoder1_value = static_cast<int64_t>(encoder1_bits);
    const double motor1_rev = static_cast<double>(encoder1_value) / cfg_.encoder_counts_per_motor_rev;
    const double wheel1_rev = motor1_rev / cfg_.gear_ratio;
    const double distance1_m = wheel1_rev * (kPi * static_cast<double>(cfg_.wheel_diameter_m));
    foot_state->positions[1] = static_cast<int32_t>(distance1_m * 1000.0);
    foot_state->update_flags[1] |= 0x10;
    
    // 底盘电机2 (0x108-0x10F) - 索引 8-15
    int motor2_start = 8;
    foot_state->servo_states[0] = raw_val[motor2_start]; // 0x108
    servo_disabled2 = (raw_val[motor2_start] == 0);
    foot_state->update_flags[0] |= 0x01;
    
    foot_state->error_codes[0] = raw_val[motor2_start + 1]; // 0x109
    foot_state->update_flags[0] |= 0x02;
    
    foot_state->run_states[0] = raw_val[motor2_start + 2]; // 0x10A
    foot_state->update_flags[0] |= 0x04;
    
    int16_t speed2 = raw_val[motor2_start + 3]; // 0x10B
    update_motor_speed_data(2, speed2);
    foot_state->speeds[0] = -speed2; // 右电机反转
    foot_state->update_flags[0] |= 0x08;
    
    // 编码器位置 (0x10C-0x10F)，与左轮使用完全一致的 64 位拼接方式。
    const uint32_t encoder2_low =
        (static_cast<uint32_t>(static_cast<uint16_t>(raw_val[motor2_start + 4])) << 16) |
        static_cast<uint16_t>(raw_val[motor2_start + 5]);
    const uint32_t encoder2_high =
        (static_cast<uint32_t>(static_cast<uint16_t>(raw_val[motor2_start + 6])) << 16) |
        static_cast<uint16_t>(raw_val[motor2_start + 7]);
    const uint64_t encoder2_bits =
        (static_cast<uint64_t>(encoder2_high) << 32) |
        static_cast<uint64_t>(encoder2_low);
    const int64_t encoder2_value = static_cast<int64_t>(encoder2_bits);

    const int64_t encoder2_corrected = -encoder2_value; // 右电机反转
    const double motor2_rev = static_cast<double>(encoder2_corrected) / cfg_.encoder_counts_per_motor_rev;
    const double wheel2_rev = motor2_rev / cfg_.gear_ratio;
    const double distance2_m = wheel2_rev * (kPi * static_cast<double>(cfg_.wheel_diameter_m));
    foot_state->positions[0] = static_cast<int32_t>(distance2_m * 1000.0);
    foot_state->update_flags[0] |= 0x10;

    // 伺服使能防抖动逻辑：首次立即使能，之后每50次才使能一次
    if (servo_disabled1 || servo_disabled2) {
        bool should_reenable = false;
        
        if (servo_first_disable_) {
            // 首次失能，立即使能
            should_reenable = true;
            servo_first_disable_ = false;
            std::printf("Foot motor servo off first time (m1=%d, m2=%d), switch on immediately\n", 
                       servo_disabled1, servo_disabled2);
        } else {
            // 非首次，计数达到阈值才使能
            servo_disable_counter_++;
            if (servo_disable_counter_ >= SERVO_REENABLE_THRESHOLD) {
                should_reenable = true;
                servo_disable_counter_ = 0;  // 重置计数器
                std::printf("Foot motor servo off %d times (m1=%d, m2=%d), switch on\n", 
                           SERVO_REENABLE_THRESHOLD, servo_disabled1, servo_disabled2);
            }
        }
        
        if (should_reenable) {
            switch_servo_mode(1);
        }
    } else {
        // 电机正常使能状态，重置标志（下次失能视为首次）
        servo_first_disable_ = true;
        servo_disable_counter_ = 0;
    }

    if (foot_state_cb_ && foot_state->complete()) {
        foot_state_cb_(*foot_state);
        foot_state->reset();
    }
}

void RobotFoot::on_modbus_read(uint16_t reg, uint8_t dev_id, const std::vector<int16_t>& raw_val) {
    if (raw_val.empty()) {
        return;
    }
    auto val =(int64_t) 0;
    if (raw_val.size() == 4) {
        val = (static_cast<int64_t>(raw_val.at(0)) << 48) |
                (static_cast<uint64_t>(raw_val.at(1)) << 32) |
                (static_cast<uint32_t>(raw_val.at(2)) << 16) |
                (static_cast<uint16_t>(raw_val.at(3)) & 0xFFFF);
    } else if (raw_val.size() == 2) {
        val = (static_cast<int32_t>(raw_val.at(0)) << 16) | (static_cast<uint16_t>(raw_val.at(1)) & 0xFFFF);
    } else {
        val = raw_val.at(0);
    }

    bool servo_disabled = false;
    bool state_complete = false;
    FootState completed_state;
    {
        std::lock_guard<std::mutex> lock(foot_state_mutex_);
        FootState *foot_state = &foot_state_;
        switch (reg) {
        case TARGET_SPEED:
            update_motor_speed_data(dev_id, static_cast<int16_t>(val));
            foot_state->speeds[dev_id - 1] = static_cast<int16_t>(val);
            foot_state->update_flags[dev_id - 1] |= 0x01;
        break;
        case ENCODER1_POS_H:
            foot_state->positions[dev_id - 1] = static_cast<int64_t>(val);
            foot_state->update_flags[dev_id - 1] |= 0x02;
        break;
        case MOTOR_TEMP:
            // foot_state->temperatures[dev_id - 1] = static_cast<int16_t>(val);
            // foot_state->update_flags[dev_id - 1] |= 0x04;
        break;
        case SERVO_STATUS:
            foot_state->servo_states[dev_id - 1] = static_cast<int16_t>(val);
            servo_disabled = (val == 0);
            foot_state->update_flags[dev_id - 1] |= 0x08;
        break;
        case RUNNING_STATUS:
            foot_state->run_states[dev_id - 1] = static_cast<int16_t>(val);
            foot_state->update_flags[dev_id - 1] |= 0x10;
        break;  
        case FAULT_CODE:
            foot_state->error_codes[dev_id - 1] = static_cast<int16_t>(val);
            foot_state->update_flags[dev_id - 1] |= 0x20;
        break;
        default:
        break;
        }

        state_complete = foot_state->complete();
        if (state_complete) {
            completed_state = *foot_state;
        }
    }

    if (servo_disabled) {
        std::printf("Foot motor %d servo off, try to switch on\n", dev_id);
        switch_servo_mode(1);
    }

    if (state_complete && foot_state_cb_) {
        foot_state_cb_(completed_state);
    }
}

void RobotFoot::update_motor_speed_data(int motor_id, int16_t rpm) {
    std::unique_lock<std::mutex> lock(speed_data_mutex_);
    if (motor_id == (int)unit::LEFT_FOOT) {
        motor_speed_data_.left_rpm = rpm;
        // motor_speed_data_.left_timestamp = now;
        motor_speed_data_.left_valid = true;
    } else if (motor_id == (int)unit::RIGHT_FOOT) {
        motor_speed_data_.right_rpm = rpm;
        // motor_speed_data_.right_timestamp = now;
        motor_speed_data_.right_valid = true;
    }
    
    if (are_both_motors_updated() && speed_data_callback_) {
        speed_data_callback_(motor_speed_data_);
    }
}

unit::RobotFoot::MotorSpeedData RobotFoot::get_motor_speed_data() const {
    return motor_speed_data_;
}

bool RobotFoot::are_both_motors_updated() const {
    return motor_speed_data_.both_updated();
}

void RobotFoot::reset_motor_data() {
    motor_speed_data_.reset();
}

void RobotFoot::set_speed_data_callback(std::function<void(const unit::RobotFoot::MotorSpeedData&)> callback) {
    speed_data_callback_ = callback;
}

} // namespace unit
