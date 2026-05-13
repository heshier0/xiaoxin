#pragma once

#include "robot_unit/common.hpp"
#include <Eigen/Dense>

#include <cstdint>
#include <functional>
#include <vector>
#include <memory>

namespace unit {

class RobotArm : IRobotUnit {
public:
    RobotArm(std::shared_ptr<udp::IUdpTransport> udp_transport,
             double tool_offset = 0.24,
             double arm_distance = 0.35,
             double base_height = 0.0);

        // 位掩码定义 每个关节六个变量
    static constexpr uint8_t TARGET_POS_UPDATE_BIT = 0x01;
    static constexpr uint8_t RUN_STATE_UPDATE_BIT = 0x02;
    static constexpr uint8_t SERVO_UPDATE_BIT = 0x04;
    static constexpr uint8_t CURRENT_POS_UPDATE_BIT = 0x08;
    static constexpr uint8_t ERROR_CODE_UPDATE_BIT = 0x10;
    //static constexpr uint8_t RUN_STATE_UPDATE_BIT = 0x20;
    static constexpr uint8_t ALL_UPDATED = 0x1F;  // 6位全1
    struct ArmSideState {
        int32_t target_pos[ARM_JOINTS_COUNT] = {0};
        int32_t current_pos[ARM_JOINTS_COUNT] = {0};
        //int16_t speeds[ARM_JOINTS_COUNT] = {0};
        int16_t servo_states[ARM_JOINTS_COUNT] = {0};
        //int16_t temperatures[ARM_JOINTS_COUNT] = {0};
        int16_t run_states[ARM_JOINTS_COUNT] = {0};
        int16_t error_codes[ARM_JOINTS_COUNT] = {0};
        uint8_t update_flags[ARM_JOINTS_COUNT] = {0}; 
        
        void reset();
        bool complete() const;
        bool positions_complete() const;
    };

    static constexpr int REG_PER_MOTOR = 8;
    static constexpr int MOTOR_COUNT = 4;
    static constexpr int TOTAL_REGS = REG_PER_MOTOR * MOTOR_COUNT;
    
    using ArmStateCallback = std::function<void(int side, const ArmSideState&)>;
    void switch_servo_mode(int left_right, int on_off);
    // 打开arm寄存器数据自动上报
    void enable_arm_state_reporting(int left_right, int on_off);
    void set_angles(int left_right, std::vector<int> angles);

    void set_arm_state_callback(ArmStateCallback cb);
    void on_modbus_read(int channel, uint16_t reg, uint8_t dev_id, const std::vector<int16_t>& raw_val);
    
    void deal_upload_value(int dev_id, const std::vector<int16_t>& raw_val);

    void query_servo_status(int left_right);
    void query_motor_temperature(int left_right);
    void query_motor_run_state(int left_right);
    void query_motor_error_code(int left_right);
    void query_motor_position(int left_right);
    void query_motor_speed(int left_right);
    
    void begin_query_round(int side);
    void query_arm_state(int arm_side);

    void welcome_wave();

    Eigen::Vector4d ik_world(int left_right, const Eigen::Vector3d& pt_world, double phi) const;
    Eigen::Vector4d ik_base(int left_right, const Eigen::Vector3d& pt_base, double phi) const;

    // 获取当前实际位置（用于闭环控制）
    std::vector<int32_t> get_current_positions(int left_right);

private:
    uint8_t arm_to_channel(int left_right) const;
    std::vector<uint8_t> arm_to_device_ids(int left_right) const;

private:
    std::mutex arm_mutex_;  // 保护 arm 操作的互斥锁
    ArmSideState left_state_;
    ArmSideState right_state_;
    ArmStateCallback arm_cb_;

    static constexpr int SERVO_REENABLE_THRESHOLD = 100;  // 首次后每100次才使能一次100*50ms
    int servo_disable_counter_ = 0;  // 失能计数器
    bool servo_first_disable_ = true;  // 首次失能标志
};

} // namespace unit
