#include "robot_unit/robot_battery.hpp"
#include "modbus.h"
#include "robot_battery.hpp"
#include <cstdio>
#include <utility>

namespace unit {

void RobotBattery::BatteryState::reset() {
    voltage = current = temperature = SOC = SOH = 0.0f;
    has_voltage = has_current = has_temperature = has_SOC = has_SOH = false;
}

bool RobotBattery::BatteryState::complete() const {
    return has_voltage && has_current && has_temperature && has_SOC && has_SOH;
}

void RobotBattery::set_battery_callback(BatteryCallback cb) {
    std::lock_guard<std::mutex> lock(battery_state_mutex_);
    battery_callback_ = std::move(cb);
}

void RobotBattery::begin_battery_query_round() {
    std::lock_guard<std::mutex> lock(battery_state_mutex_);
    state_.reset();
}

void RobotBattery::query_battery_all_states() {
    begin_battery_query_round();
    query_battery_voltage();
    query_battery_current();
    query_battery_temperature();
    query_battery_SOC();
    query_battery_SOH();
}

void RobotBattery::query_battery_voltage() {
        if (!udp_transport_->is_valid()) {
            std::perror("udp_transport is not valid when query battery voltage\n");
            return;
        }
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_battery_voltage_get_frame(BATTERY_ID);
        //print_hex(modbus_frame.buf.get(), modbus_frame.len);
        udp::UdpTransport::pack_udp_frame(Normal, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        //print_hex(udp_frame.buf.get(), udp_frame.len);
    }
    void RobotBattery::query_battery_current() {
        if (!udp_transport_->is_valid()) {
            std::perror("udp_transport is not valid when query battery current\n");
            return;
        }
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_battery_current_get_frame(BATTERY_ID);
        //print_hex(modbus_frame.buf.get(), modbus_frame.len);
        udp::UdpTransport::pack_udp_frame(Normal, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        //print_hex(udp_frame.buf.get(), udp_frame.len);
    }
    void RobotBattery::query_battery_temperature() {
        if (!udp_transport_->is_valid()) {
            std::perror("udp_transport is not valid when query battery temperature\n");
            return;
        }
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_battery_temperature_get_frame(BATTERY_ID);
        //print_hex(modbus_frame.buf.get(), modbus_frame.len);
        udp::UdpTransport::pack_udp_frame(Normal, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        //print_hex(udp_frame.buf.get(), udp_frame.len);
    }
    void RobotBattery::query_battery_SOC() {
        if (!udp_transport_->is_valid()) {
            std::perror("udp_transport is not valid when query battery SOC\n");
            return;
        }
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_battery_SOC_get_frame(BATTERY_ID);
        //print_hex(modbus_frame.buf.get(), modbus_frame.len);
        udp::UdpTransport::pack_udp_frame(Normal, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);
    }
    void RobotBattery::query_battery_SOH() {
        if (!udp_transport_->is_valid()) {
            std::perror("udp_transport is not valid when query battery SOH\n");
            return;
        }
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_battery_SOH_get_frame(BATTERY_ID);
        //print_hex(modbus_frame.buf.get(), modbus_frame.len);
        udp::UdpTransport::pack_udp_frame(Normal, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        //print_hex(udp_frame.buf.get(), udp_frame.len);
    }
    void RobotBattery::reset_system() {
        if (!udp_transport_->is_valid()) {
            std::perror("udp_transport is not valid when reset system\n");
            return;
        }
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_stm32_reset_frame(BATTERY_ID);
        //print_hex(modbus_frame.buf.get(), modbus_frame.len);
        udp::UdpTransport::pack_udp_frame(Normal, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        //print_hex(udp_frame.buf.get(), udp_frame.len);
    }
    void RobotBattery::restart_mcu() {
        if (!udp_transport_->is_valid()) {
            std::perror("udp_transport is not valid when restart mcu\n");
            return;
        }
        udp::frame_t udp_frame;
        // 设备地址 0x01，寄存器 0x0087 写 1：01 06 00 87 00 01 f8 23
        auto modbus_frame = ModbusBuilder::build_mcu_restart_frame(0x01);
        udp::UdpTransport::pack_udp_frame(Normal, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
    }
    void RobotBattery::switch_ultrasonic(uint16_t enable) {
        if (!udp_transport_->is_valid()) {
            std::perror("udp_transport is not valid when switch ultrasonic\n");
            return;
        }
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_stm32_ultrasonic_enable_frame(US_ID, enable);
        //print_hex(modbus_frame.buf.get(), modbus_frame.len);
        udp::UdpTransport::pack_udp_frame(Normal, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        //print_hex(udp_frame.buf.get(), udp_frame.len);
    }
    
    void RobotBattery::on_modbus_read(uint16_t reg, uint8_t dev_id, const std::vector<int16_t>& raw_val) {
        if (raw_val.empty()) {
            return;
        } 

        uint16_t value = static_cast<uint16_t>(raw_val.at(0));
        std::unique_lock<std::mutex> lock(battery_state_mutex_);
        switch (reg) {
        case BATTERY_VOLTAGE:
            state_.voltage = value / 100.0f;   
            state_.has_voltage = true;
        break;
        case BATTERY_CHARGE_CURRENT:
            state_.current = value / 100.0f; 
            state_.has_current = true;
        break;
        case BATTERY_BOARD_TEMP:
            state_.temperature = value;
            state_.has_temperature = true;
        break;
        case BATTERY_SOC:
            state_.SOC = value;
            state_.has_SOC = true;
        break;
        case BATTERY_SOH:
            state_.SOH = value;
            state_.has_SOH = true;
        break;
        default:
        break;
        }

        if (state_.complete() && battery_callback_) {
            auto cb  = battery_callback_;
            auto st  = state_;
            lock.unlock();
            cb(st);  // 通知上层：这一轮电池状态已收齐
        }
    }

    void RobotBattery::deal_upload_value(const std::vector<int16_t>& raw_val) {
        if (raw_val.empty() || raw_val.size() < 9) {
            std::printf("raw_val is empty or size is not 9\n");
            return;
        }
        std::unique_lock<std::mutex> lock(battery_state_mutex_);

        //auto& state_ = state_;

        //数据处理
        state_.voltage = static_cast<float>(raw_val.at(0)) / 100.0f;   
        state_.has_voltage = true;
        state_.current = static_cast<float>(raw_val.at(5)) / 100.0f; 
        state_.has_current = true;
        state_.temperature = raw_val.at(8);
        state_.has_temperature = true;
        state_.SOC = raw_val.at(2);
        state_.has_SOC = true;
        state_.SOH = raw_val.at(4);
        state_.has_SOH = true;

        if (state_.complete() && battery_callback_) {
            auto cb  = battery_callback_;
            auto st  = state_;
            lock.unlock();
            cb(st);  // 通知上层：这一轮电池状态已收齐
        }
    }

} // namespace unit
