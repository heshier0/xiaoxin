#include "robot_unit/robot_arm.hpp"
#include "common.hpp"
#include "modbus.h"
#include "robot_arm.hpp"
#include <chrono>
#include <cstdio>
#include <thread>
#include <utility>
#include <stdexcept>

namespace unit {

RobotArm::RobotArm(std::shared_ptr<udp::IUdpTransport> udp_transport,
                   double tool_offset,
                   double arm_distance,
                   double base_height)
    : IRobotUnit(std::move(udp_transport)) {}

void RobotArm::ArmSideState::reset() {
    for (size_t i = 0; i < ARM_JOINTS_COUNT; ++i) {
        // target_pos[i] = 0;
        // current_pos[i] = 0;
        // // speeds[i] = 0;
        // servo_states[i] = 0;
        // //temperatures[i] = 0;
        // run_states[i] = 0;
        // error_codes[i] = 0;
        // // valid[i] = false;
        update_flags[i] = 0;
    }
}

bool RobotArm::ArmSideState::complete() const {
    for (size_t i = 0; i < ARM_JOINTS_COUNT; ++i) {
        // if (!valid[i]) return false;
        if ((update_flags[i] & ALL_UPDATED) != ALL_UPDATED) return false;
    }
    return true;
}

bool RobotArm::ArmSideState::positions_complete() const {
    for (size_t i = 0; i < ARM_JOINTS_COUNT; ++i) {
        if ((update_flags[i] & TARGET_POS_UPDATE_BIT) == 0) {
            return false;
        }
    }
    return true;
}

void RobotArm::set_arm_state_callback(ArmStateCallback cb) {
    arm_cb_ = std::move(cb);
}

uint8_t RobotArm::arm_to_channel(int left_right) const {
    if (left_right == LEFT_ARM) {
        return Left_arm;
    } else if (left_right == RIGHT_ARM) {
        return Right_arm;
    } else {
        return 0;
    }
}

std::vector<uint8_t> RobotArm::arm_to_device_ids(int left_right) const {
    if (left_right == LEFT_ARM) {
        return {LEFT_ARM_JOINT1, LEFT_ARM_JOINT2, LEFT_ARM_JOINT3, LEFT_ARM_JOINT4};
    } else if (left_right == RIGHT_ARM) {
        return {RIGHT_ARM_JOINT1, RIGHT_ARM_JOINT2, RIGHT_ARM_JOINT3, RIGHT_ARM_JOINT4};
    } else {
        return {};
    }
}

void RobotArm::begin_query_round(int side) {
    if (side == LEFT_ARM)  left_state_.reset();
    if (side == RIGHT_ARM) right_state_.reset();
}

void RobotArm::query_servo_status(int left_right) {
    if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when query arm joint positions\n");
            return;
    }
    const uint8_t channel = arm_to_channel(left_right);
    const auto device_ids = arm_to_device_ids(left_right);
    if (channel == 0 || device_ids.empty()) {
        std::perror("RobotArm::query_servo_status invalid left_right\n");
        return;
    }
    
    for (const auto& dev_id : device_ids) {
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_motor_servo_state_frame(dev_id);
        udp::UdpTransport::pack_udp_frame(channel, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);
    }
}

void RobotArm::query_motor_error_code(int left_right) {
    if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when query arm joint positions\n");
            return;
    }
    const uint8_t channel = arm_to_channel(left_right);
    const auto device_ids = arm_to_device_ids(left_right);
    if (channel == 0 || device_ids.empty()) {
        std::perror("RobotArm::query_motor_error_code invalid left_right\n");
        return;
    }
    
    for (const auto& dev_id : device_ids) {
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_motor_error_code_frame(dev_id);
        udp::UdpTransport::pack_udp_frame(channel, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);
    }
}

void RobotArm::query_motor_position(int left_right) {
    if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when query arm joint positions\n");
            return;
    }
    const uint8_t channel = arm_to_channel(left_right);
    const auto device_ids = arm_to_device_ids(left_right);
    if (channel == 0 || device_ids.empty()) {
        std::perror("RobotArm::query_motor_position invalid left_right\n");
        return;
    }
    
    for (const auto& dev_id : device_ids) {
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_motor_position_value_frame(dev_id);
        udp::UdpTransport::pack_udp_frame(channel, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);
    }
}

void RobotArm::query_motor_run_state(int left_right) {
    if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when query arm joint positions\n");
            return;
    }
    const uint8_t channel = arm_to_channel(left_right);
    const auto device_ids = arm_to_device_ids(left_right);
    if (channel == 0 || device_ids.empty()) {
        std::perror("RobotArm::query_motor_run_state invalid left_right\n");
        return;
    }
    
    for (const auto& dev_id : device_ids) {
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_motor_run_state_frame(dev_id);
        udp::UdpTransport::pack_udp_frame(channel, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);
    }
}

void RobotArm::query_motor_speed(int left_right) {
    if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when query arm joint positions\n");
            return;
    }
    const uint8_t channel = arm_to_channel(left_right);
    const auto device_ids = arm_to_device_ids(left_right);
    if (channel == 0 || device_ids.empty()) {
        std::perror("RobotArm::query_motor_speed invalid left_right\n");
        return;
    }
    
    for (const auto& dev_id : device_ids) {
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_motor_speed_value_frame(dev_id);
        udp::UdpTransport::pack_udp_frame(channel, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);
    }
}

void RobotArm::query_motor_temperature(int left_right) {
    if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when query arm joint positions\n");
            return;
    }
    const uint8_t channel = arm_to_channel(left_right);
    const auto device_ids = arm_to_device_ids(left_right);
    if (channel == 0 || device_ids.empty()) {
        std::perror("RobotArm::query_motor_temperature invalid left_right\n");
        return;
    }
    
    for (const auto& dev_id : device_ids) {
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_motor_temperature_frame(dev_id);
        udp::UdpTransport::pack_udp_frame(channel, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);
    }
}


void RobotArm::query_arm_state(int arm_side) {
    //begin_query_round(arm_side);
    query_servo_status(arm_side);
    query_motor_temperature(arm_side);
    query_motor_run_state(arm_side);
    query_motor_error_code(arm_side);
    query_motor_position(arm_side);
    query_motor_speed(arm_side);
}

void RobotArm::deal_upload_value(int side, const std::vector<int16_t>& raw_val) {
    if (raw_val.empty()) {
        return;
    }

    // 判断是左臂还是右臂
    ArmSideState* state = nullptr;
    std::lock_guard<std::mutex> lock(arm_mutex_);

    if (side == LEFT_ARM) {
        // 不重置，保留上一次的有效值
        state = &left_state_;
    } else if (side == RIGHT_ARM) {
        // 不重置，保留上一次的有效值
        state = &right_state_;
    } else {
        return;
    }

    if (raw_val.size() < TOTAL_REGS) {
        return; // 数据不足
    }

    bool servo_disabled = false;

    // 遍历每个电机
    for (int motor_idx = 0; motor_idx < MOTOR_COUNT; motor_idx++) {
        int start_idx = motor_idx * REG_PER_MOTOR;
        
        // 伺服状态 (0x120, 0x128, ...)
        state->servo_states[motor_idx] = raw_val[start_idx];
        state->update_flags[motor_idx] |= SERVO_UPDATE_BIT;
        servo_disabled = (raw_val[start_idx] == 0);

        // 故障码 (0x121, 0x129, ...)
        state->error_codes[motor_idx] = raw_val[start_idx + 1];
        state->update_flags[motor_idx] |= ERROR_CODE_UPDATE_BIT;
        
        // 运行模式 (0x122, 0x12A, ...)
        state->run_states[motor_idx] = raw_val[start_idx + 2];
        state->update_flags[motor_idx] |= RUN_STATE_UPDATE_BIT;
        
        // 目标位置 (0x123-0x124, 0x12B-0x12C, ...)
        int32_t target_pos = (static_cast<int32_t>(raw_val[start_idx + 3]) << 16) | 
                              (static_cast<uint16_t>(raw_val[start_idx + 4]) & 0xFFFF);
        state->target_pos[motor_idx] = target_pos;
        state->update_flags[motor_idx] |= TARGET_POS_UPDATE_BIT;
        
        // 当前位置 (0x125-0x126, 0x12D-0x12E, ...)
        int32_t current_pos = (static_cast<int32_t>(raw_val[start_idx + 5]) << 16) | 
                              (static_cast<uint16_t>(raw_val[start_idx + 6]) & 0xFFFF);
        
        // 异常值检测：如果值过大或过小，使用上一次的有效值
        // 90度对应的ticks值：90度 = π/2弧度，ticks = (π/2) * (1638400/π) = 819200
        constexpr int32_t MAX_ABS_POS = 819200; // 正负90度对应的ticks值
        if (abs(current_pos) > MAX_ABS_POS) {
            // 使用上一次的值，不更新
            state->update_flags[motor_idx] |= CURRENT_POS_UPDATE_BIT;
        } else {
            // 值合理，更新为新值
            state->current_pos[motor_idx] = current_pos;
            state->update_flags[motor_idx] |= CURRENT_POS_UPDATE_BIT;
        }
        
        // 第7个寄存器是保留位，跳过
    }

       // 伺服使能防抖动逻辑：首次立即使能，之后每50次才使能一次
    if (servo_disabled) {
        bool should_reenable = false;
        //计数达到阈值才使能
        servo_disable_counter_++;
        if (servo_disable_counter_ >= SERVO_REENABLE_THRESHOLD) {
            should_reenable = true;
            servo_disable_counter_ = 0;  // 重置计数器
            std::printf("Arm motor servo off %d times (m=%d), switch on\n", 
                        SERVO_REENABLE_THRESHOLD, servo_disabled);
        }

        if (should_reenable) {
            switch_servo_mode(side, 1);
        }
    } else {
        // 电机正常使能状态，重置标志（下次失能视为首次）
        servo_disable_counter_ = 0;
    }

    if (arm_cb_ && (state->complete())) {
        //std::printf("RobotArm::on_modbus_read arm %d state complete, invoking callback\n", side);
        arm_cb_(side, *state);
        state->reset();
    }
}

void RobotArm::on_modbus_read(int channel, uint16_t reg, uint8_t dev_id, const std::vector<int16_t>& raw_val)
    {
        if (raw_val.empty()) {
            return;
        }
        int32_t val = 0;
        if (raw_val.size() >= 2) {
            val = (static_cast<int32_t>(raw_val.at(0)) << 16) | (static_cast<uint16_t>(raw_val.at(1)) & 0xFFFF);
        } else {
            val = raw_val.at(0);
        }

        int joint_index = -1;
        // if (reg != TARGET_POS_H) {
        //     return;
        // }

        switch (dev_id) {
        case LEFT_ARM_JOINT1: 
        case RIGHT_ARM_JOINT1:
            joint_index = 0; 
            break;
        case LEFT_ARM_JOINT2:
        case RIGHT_ARM_JOINT2:
            joint_index = 1;
            break;
        case LEFT_ARM_JOINT3:
        case RIGHT_ARM_JOINT3:
            joint_index = 2;
            break;
        case LEFT_ARM_JOINT4:
        case RIGHT_ARM_JOINT4:  
            joint_index = 3;
            break;
        default:
            return;
        }

        ArmSideState* state = nullptr;
        int side = -1;
        if (channel == Left_arm) {
            state = &left_state_;
            side  = LEFT_ARM;
        } else if (channel == Right_arm) {
            state = &right_state_;
            side  = RIGHT_ARM;
        } else {
            return;
        }
        if (!state || joint_index < 0 || joint_index >= (int)ARM_JOINTS_COUNT) {
            return;
        }
        
        switch (reg) {
        case ENCODER1_POS_H:
            state->target_pos[joint_index] = val;   // 或者做一层 raw->angle 转换
            state->update_flags[joint_index] |= TARGET_POS_UPDATE_BIT;
        break;
        case TARGET_SPEED:
            // state->speeds[joint_index] = val;
            // state->update_flags[joint_index] |= SPEED_UPDATE_BIT;
        break;
        case SERVO_STATUS:
            state->servo_states[joint_index] = val;
            if (val == 0) {
                switch_servo_mode(side, 1); // 如果发现舵机关闭，自动打开
            }
            state->update_flags[joint_index] |= SERVO_UPDATE_BIT;
        break;
        case MOTOR_TEMP:
            // state->temperatures[joint_index] = val;
            // state->update_flags[joint_index] |= TEMP_UPDATE_BIT;
        break;
        case RUNNING_STATUS:
            state->run_states[joint_index] = val;
            state->update_flags[joint_index] |= RUN_STATE_UPDATE_BIT;
        break;
        case FAULT_CODE:
            state->error_codes[joint_index] = val;
            state->update_flags[joint_index] |= ERROR_CODE_UPDATE_BIT;
        break;
        default:
        break;
        }
        // state->valid[joint_index]  = true;

        if (arm_cb_ && (state->complete() || state->positions_complete())) {
            arm_cb_(side, *state);
        }
    }
void RobotArm::switch_servo_mode(int left_right, int on_off) {
    const uint8_t* joints = nullptr;
    int channel = 0x0;

    if (!udp_transport_->is_valid()) {
        std::perror("[RobotArm]:UdpTransport is not valid when switch arm motor servo\n");
        return;
    }

    std::printf("[RobotArm]:switch arm servo mode\n");

    if (left_right == LEFT_ARM) {
        joints = Left_Arm_Joints;
        channel = Left_arm;
    } else if (left_right == RIGHT_ARM) {
        joints = Right_Arm_Joints;
        channel = Right_arm;
    } else {
        return;
    }

    for (size_t i = 0; i < ARM_JOINTS_COUNT; ++i) {
        udp::frame_t udp_frame;
        auto motor = ModbusBuilder::build_motor_servo_frame(joints[i], on_off);
        if (!motor.buf) {
            std::perror("[RobotArm]:modbus frame pack failed when enable servo");
            return;
        }
        //print_hex(motor.buf.get(), motor.len);
        udp::UdpTransport::pack_udp_frame(channel, motor.buf.get(), motor.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        print_hex(udp_frame.buf.get(), udp_frame.len);
    }
}
void RobotArm::set_angles(int left_right, std::vector<int> angles) {
    std::lock_guard<std::mutex> lock(arm_mutex_);
    
    const uint8_t* joints = nullptr;
    int channel = 0x0;

    if (!udp_transport_->is_valid()) {
        std::perror("[RobotArm]:UdpTransport is not valid when set arm angles\n");
        return;
    }

    if (left_right == LEFT_ARM) {
        joints = Left_Arm_Joints;
        channel = Left_arm;
    } else if (left_right == RIGHT_ARM) {
        joints = Right_Arm_Joints;
        channel = Right_arm;
    } else {
    }
    std::printf("[RobotArm]:set arm angles\n");

    for (size_t i = 0; i < ARM_JOINTS_COUNT; ++i) {
        udp::frame_t udp_frame;
        //加入减速比,将实际角度转换为电机位置值
        auto motor = ModbusBuilder::build_motor_angle_frame(joints[i], angles[i]);
        //print_hex(motor.buf.get(), motor.len);
        udp::UdpTransport::pack_udp_frame(channel, motor.buf.get(), motor.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        print_hex(udp_frame.buf.get(), udp_frame.len);
    }
}
    // 打开arm寄存器数据自动上报
    void RobotArm::enable_arm_state_reporting(int left_right, int on_off) {
        // const uint8_t* joints = nullptr;
        // int channel = 0x0;

        if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when set arm angles\n");
            return;
        }

        if (left_right == LEFT_ARM) {
            std::printf("[RobotArm]:try to switch left arm state reporting on\n");
            // joints = Left_Arm_Joints;
            // channel = Left_arm;
            udp::frame_t udp_frame;
            auto motor = ModbusBuilder::build_motor_state_reporting_frame(1, LEFT_ARM_MOTOR_PUSH_ENABLE, on_off);
            //print_hex(motor.buf.get(), motor.len);
            udp::UdpTransport::pack_udp_frame(Normal, motor.buf.get(), motor.len, udp_frame);
            udp_transport_->send_udp_frame(udp_frame, 1);
            print_hex(udp_frame.buf.get(), udp_frame.len);
            /*for (size_t i = 0; i < ARM_JOINTS_COUNT; ++i) {
                udp::frame_t udp_frame;
                auto motor = ModbusBuilder::build_motor_state_reporting_frame(joints[i], LEFT_ARM_MOTOR_PUSH_ENABLE, on_off);
                print_hex(motor.buf.get(), motor.len);
                udp::UdpTransport::pack_udp_frame(Normal, motor.buf.get(), motor.len, udp_frame);
                udp_transport_->send_udp_frame(udp_frame, 1);
                print_hex(udp_frame.buf.get(), udp_frame.len);
            }*/
        } else if (left_right == RIGHT_ARM) {
            std::printf("[RobotArm]:try to switch right arm state reporting on\n");
            // joints = Right_Arm_Joints;
            // channel = Right_arm;
            udp::frame_t udp_frame;
            auto motor = ModbusBuilder::build_motor_state_reporting_frame(1, RIGHT_ARM_MOTOR_PUSH_ENABLE, on_off);
            //print_hex(motor.buf.get(), motor.len);
            udp::UdpTransport::pack_udp_frame(Normal, motor.buf.get(), motor.len, udp_frame);
            udp_transport_->send_udp_frame(udp_frame, 1);
            print_hex(udp_frame.buf.get(), udp_frame.len);
            /*for (size_t i = 0; i < ARM_JOINTS_COUNT; ++i) {
                udp::frame_t udp_frame;
                auto motor = ModbusBuilder::build_motor_state_reporting_frame(joints[i], RIGHT_ARM_MOTOR_PUSH_ENABLE, on_off);
                print_hex(motor.buf.get(), motor.len);
                udp::UdpTransport::pack_udp_frame(Normal, motor.buf.get(), motor.len, udp_frame);
                udp_transport_->send_udp_frame(udp_frame, 1);
                print_hex(udp_frame.buf.get(), udp_frame.len);
            }*/
        } else {
            return;
        }
    }
void RobotArm::welcome_wave() {
    // Run a simple wave animation on the right arm without blocking the caller.
    std::thread([this]() {
    const int wave_side = RIGHT_ARM;
    std::vector<int> pose{ -70, -10, -10, 0}; // raise arm to a waving posture 
    set_angles(wave_side, pose);
    std::this_thread::sleep_for(std::chrono::milliseconds(4500));

    int swing_high = 85;
    int swing_low  = 0;
    for (int i = 0; i < 4; ++i) {
    if (i < 3)
        swing_low = 60;
        pose[3] = swing_high;
        set_angles(wave_side, pose);
        std::this_thread::sleep_for(std::chrono::milliseconds(4000));

    std::perror("welcome_wave stage 1\n");


        pose[3] = swing_low;
        set_angles(wave_side, pose);
        std::this_thread::sleep_for(std::chrono::milliseconds(4000));
    std::perror("welcome_wave stage 2\n");

    }

    std::perror("welcome_wave stage 3\n");

        pose = {0, 0, 0, 0};
        set_angles(wave_side, pose);
//	std::this_thread::sleep_for(std::chrono::milliseconds(2000));


}).detach();
}


// static inline bool is_left(int side) {
//     return side == LEFT_ARM;
// }

// static inline bool is_right(int side) {
//     return side == RIGHT_ARM;
// }

std::vector<int32_t> RobotArm::get_current_positions(int left_right) {
    std::lock_guard<std::mutex> lock(arm_mutex_);
    const ArmSideState& state = (left_right == LEFT_ARM) ? left_state_ : right_state_;
    std::vector<int32_t> positions(ARM_JOINTS_COUNT);
    for (size_t i = 0; i < ARM_JOINTS_COUNT; ++i) {
        positions[i] = state.current_pos[i];
    }
    return positions;
}

} // namespace unit
