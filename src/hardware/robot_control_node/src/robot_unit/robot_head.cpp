#include "robot_unit/robot_head.hpp"
#include "modbus.h"
#include <algorithm>
#include <cstdio>
#include <optional>
#include <utility>

#include "rclcpp/rclcpp.hpp"

namespace unit {

void RobotHead::set_head_state_callback(HeadStateCallback cb) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    head_cb_ = std::move(cb);
}

//配合stm32固件的stepper控制逻辑，发送更新命令
void RobotHead::update_head(int direction) {
        if (!udp_transport_->is_valid()) {
            std::perror("udp_transport is not valid when update head\n");
            return;
        } 
        udp::frame_t frame;
        auto modbus_frame = ModbusBuilder::build_stepper_update(direction);
        udp::UdpTransport::pack_udp_frame(Chassis, modbus_frame.buf.get(), modbus_frame.len, frame);
        udp_transport_->send_udp_frame(frame, 1);
        print_hex(frame.buf.get(), frame.len);
    }

void RobotHead::set_head_position(int direction, int pos){
    if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when set head target pos\n");
        return;
    }

    RCLCPP_INFO(rclcpp::get_logger("robot_foot"), 
        "RobotHead send position command: direction=%d pos=%d", 
        direction, pos);

    udp::frame_t frame;
    auto modbus_frame = ModbusBuilder::build_stepper_target_pos(direction, pos);
    udp::UdpTransport::pack_udp_frame(Chassis, modbus_frame.buf.get(), modbus_frame.len, frame);
    udp_transport_->send_udp_frame(frame, 1);
    print_hex(frame.buf.get(), frame.len);
}

void RobotHead::begin_head_position_query(){
    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        //std::printf("RobotHead::begin_head_position_query\n");
        head_state_.reset();
    }
}

void RobotHead::query_head_positions(){
    begin_head_position_query();
    query_head_current_position(HEAD_H_ID);
    query_head_current_position(HEAD_V_ID);
    query_head_max_position(HEAD_H_ID);
    query_head_max_position(HEAD_V_ID);
}

void RobotHead::query_head_current_position(int direction){
    if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when get head current pos\n");
        return;
    }

    udp::frame_t udp_frame;
    auto modbus_frame = ModbusBuilder::build_stepper_current_pos_get(direction);
    // print_hex(modbus_frame.buf.get(), modbus_frame.len);
    udp::UdpTransport::pack_udp_frame(Chassis, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
    udp_transport_->send_udp_frame(udp_frame, 1);
    // print_hex(udp_frame.buf.get(), udp_frame.len);
    return;
}
void RobotHead::query_head_max_position(int direction){
    if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when get head max position\n");
        return;
    }

    udp::frame_t udp_frame;
    auto modbus_frame = ModbusBuilder::build_stepper_total_travel_get(direction);
    // print_hex(modbus_frame.buf.get(), modbus_frame.len);
    udp::UdpTransport::pack_udp_frame(Chassis, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
    // print_hex(udp_frame.buf.get(), udp_frame.len);
    udp_transport_->send_udp_frame(udp_frame, 1);
    return;
}

void RobotHead::apply_step_delta(int horiz_step, int vert_step) {
    auto clamp = [](int v, int lo, int hi) {
        if (v < lo) return lo;
        if (v > hi) return hi;
        return v;
    };

    int horiz_target = 0;
    int vert_target  = 0;
    bool send_h = false;
    bool send_v = false;

    auto apply_axis = [&](uint8_t dev_id, int step, int& target) -> bool {
        if (step == 0) {
            std::printf("RobotHead::apply_step_delta dev=0x%02X no step change\n", dev_id);
            return false;
        }

        int current = 0;
        int total = 0;
        if (dev_id == HEAD_H_ID) {
            auto lo = 0;
            auto hi = head_state_.h_total_travel;
            current = head_state_.h_current_pos;
            total = head_state_.h_total_travel;
            target = clamp(current + step, lo, hi);
            // 不要在这里更新 head_state_.h_current_pos，等待 Modbus 反馈
        } else if (dev_id == HEAD_V_ID) {
            auto lo = 0;
            auto hi = head_state_.v_total_travel;
            current = head_state_.v_current_pos;
            total = head_state_.v_total_travel;
            target = clamp(current + step, lo, hi);
            // 不要在这里更新 head_state_.v_current_pos，等待 Modbus 反馈
        }

        std::printf("RobotHead::apply_step_delta dev=0x%02X current=%d total=%d step=%d -> target=%d (lim[%d,%d])\n",
                    dev_id, 
                    current,
                    total,
                    step, target,
                    0, total);
        return true;
    };

    {
        std::lock_guard<std::mutex> lock(state_mutex_);
        send_h = apply_axis(HEAD_H_ID, horiz_step, horiz_target);
        send_v = apply_axis(HEAD_V_ID, vert_step, vert_target);
    }

    if (send_h) {
        set_head_position(HEAD_H_ID, horiz_target);
        RCLCPP_INFO(rclcpp::get_logger("robot_head"), 
        "RobotHead horizontal set to target pos: %d", 
        horiz_target);
    }
    if (send_v) {
        set_head_position(HEAD_V_ID, vert_target);
        RCLCPP_INFO(rclcpp::get_logger("robot_head"), 
        "RobotHead vertical set to target pos: %d", 
        vert_target);
    }
}

void RobotHead::on_modbus_read(uint16_t reg, uint8_t dev_id, const std::vector<int16_t>& raw_val) {
    if (raw_val.size() < 2) {
        return;
    }
    auto& state = head_state_;
    if (reg == STEPPER_GET_CURRENT_POS_HIGH) {
        if (dev_id == HEAD_H_ID) {
            state.h_current_pos = raw_val.at(0) << 16 | static_cast<uint16_t>(raw_val.at(1));
            state.updated_fields |= 0x01;
            //std::printf("[RobotHead] H current position updated: h_current_pos=%d\n", state.h_current_pos);
        } else if (dev_id == HEAD_V_ID) {
            state.v_current_pos = raw_val.at(0) << 16 | static_cast<uint16_t>(raw_val.at(1));
            state.updated_fields |= 0x02;
            //std::printf("[RobotHead] V current position updated: v_current_pos=%d\n", state.v_current_pos);
        }
    } else if (reg == STEPPER_TOTAL_TRAVEL_HIGH) {
        if (dev_id == HEAD_H_ID) {
            state.h_total_travel = raw_val.at(0) << 16 | static_cast<uint16_t>(raw_val.at(1));
            state.updated_fields |= 0x04;
            } else if (dev_id == HEAD_V_ID) {
            state.v_total_travel = raw_val.at(0) << 16 | static_cast<uint16_t>(raw_val.at(1));
            state.updated_fields |= 0x08;
        }
    }

    if (state.completed() && head_cb_) {
        auto cb = head_cb_;
        cb(state);
    }
}
void RobotHead::reset() {
    if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when reset positon");
        return;
    }

    for ( int i = 0; i < 2; i++) {
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_stepper_turn_center(i+0x03, 1);
        //print_hex(modbus_frame.buf.get(), modbus_frame.len);
        // udp_transport_->pack_udp_frame(Chassis, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp::UdpTransport::pack_udp_frame(Chassis, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);
    }
    return;
}
void RobotHead::turn_front(){
    if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when turn front");
        return;
    }

    set_head_position(HEAD_V_ID, 20000);
    set_head_position(HEAD_H_ID, 42000);
    return;
}
void RobotHead::node(int up_down){
        if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when node head");
        return;
    }
    //获取当前的行程

    //设置目标行程
    if (up_down == HEAD_UP) {            
        set_head_position(HEAD_V_ID, 2000);
    } else {                          
        set_head_position(HEAD_V_ID, 40000);
    }
}
void RobotHead::shake(int left_right){
    if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when shake");
        return;
    }
    //获取当前的行程

    //设置目标行程
    if (left_right == HEAD_LEFT) { 
        set_head_position(HEAD_H_ID, 82000);
    } else {//right
        set_head_position(HEAD_H_ID, 20000);
    }
}

// 打开底盘寄存器数据自动上报
void RobotHead::enable_head_state_reporting(int on_off) {
    if (!udp_transport_->is_valid()) {
        std::perror("udp_transport is not valid when enable head state reporting\n");
        return;
    }
    std::printf("[RobotHead]:try to switch head state reporting on\n");
    for (int i = 0; i < 2; ++i) {
        udp::frame_t udp_frame;
        auto motor = ModbusBuilder::build_motor_state_reporting_frame(i + 3, CHASSIS_MOTOR_PUSH_ENABLE, on_off);
        print_hex(motor.buf.get(), motor.len);
        udp::UdpTransport::pack_udp_frame(Normal, motor.buf.get(), motor.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        print_hex(udp_frame.buf.get(), udp_frame.len);
    }
}

void RobotHead::deal_upload_value(const std::vector<int16_t>& data) {
    if (data.size() < 8) {
        //std::printf("[RobotHead]:data size is not 8\n");
        return;
    }

    std::lock_guard<std::mutex> lock(state_mutex_);

    auto& state = head_state_;

    //reset();          // 先清零 updated_fields 由于单片机上传的数据不稳定 先不reset

    // 解析步进电机3数据 (0x110-0x113) - 索引 0-3
    // 0x110-0x111: 当前位置高位和低位
    state.v_current_pos = (static_cast<int32_t>(data[0]) << 16) | (static_cast<uint16_t>(data[1]) & 0xFFFF);
    state.updated_fields |= 0x01;  // bit 4

    // 0x112-0x113: 总行程高位和低位
    state.v_total_travel = (static_cast<int32_t>(data[2]) << 16) | (static_cast<uint16_t>(data[3]) & 0xFFFF);
    state.updated_fields |= 0x02;  // bit 5

    // 解析步进电机4数据 (0x114-0x117) - 索引 4-7
    // 0x114-0x115: 当前位置高位和低位
    state.h_current_pos = (static_cast<int32_t>(data[4]) << 16) | (static_cast<uint16_t>(data[5]) & 0xFFFF);
    state.updated_fields |= 0x04;  // bit 6

    // 0x116-0x117: 总行程高位和低位
    state.h_total_travel = (static_cast<int32_t>(data[6]) << 16) | (static_cast<uint16_t>(data[7]) & 0xFFFF);
    state.updated_fields |= 0x08;  // bit 7

    // 检查是否所有数据都已更新，如果是则触发回调
    if (state.completed() && head_cb_) {
        //std::printf("[RobotHead]:head callback.\n");
        auto cb = head_cb_;
        cb(state);
    }
}


} // namespace unit
