#pragma once

#include <memory>
#include <cstdint>
#include <vector>

//modbus
class ModbusFrame {
public:
    std::unique_ptr<uint8_t[]> buf;   // 动态分配的完整 RTU 帧（地址+功能码+PDU+CRC）
    size_t len;                       // 帧长度（字节）

    ModbusFrame() : len(0) {}
    ModbusFrame(size_t size) : buf(new uint8_t[size]), len(size) {}
    ModbusFrame(ModbusFrame&& other) noexcept : buf(std::move(other.buf)), len(other.len) { other.len = 0; }
    ModbusFrame& operator=(ModbusFrame&& other) noexcept {
        if (this != &other) {
            buf = std::move(other.buf);
            len = other.len;
            other.len = 0;
        }
        return *this;
    }
};

class ModbusBuilder {
public:
    //Arm 
    static ModbusFrame build_motor_device_id_frame(int id);
    static ModbusFrame build_motor_servo_frame(int id, int enable);

    //速度模式使用
    static ModbusFrame build_motor_speed_mode_frame(int id, int enable);
    static ModbusFrame build_motor_speed_frame(int id, int16_t speed);
    //位置模式使用
    static ModbusFrame build_motor_angle_frame(int id, int angle);
    //状态读取
    static ModbusFrame build_motor_servo_state_frame(int id);
    static ModbusFrame build_motor_speed_value_frame(int id);
    static ModbusFrame build_motor_position_value_frame(int id);
    static ModbusFrame build_motor_error_code_frame(int id);
    static ModbusFrame build_motor_temperature_frame(int id);
    static ModbusFrame build_motor_run_state_frame(int id);

    //Hand
    //targets 包含9个关节位置，9个关节速度
    static ModbusFrame build_hand_target_set_frame(int id, const std::vector<uint16_t>& targets);
    static ModbusFrame build_hand_position_get_frame(int id);
    static ModbusFrame build_hand_speed_get_frame(int id);
    static ModbusFrame build_hand_loads_get_frame(int id);
    static ModbusFrame build_loads_get_frame(int id);    
    static ModbusFrame build_hand_voltages_get_frame(int id);
    static ModbusFrame build_hand_temperature_get_frame(int id);
    static ModbusFrame build_hand_error_flags_get_frame(int id);
    static ModbusFrame build_hand_move_flags_get_frame(int id); 
    static ModbusFrame build_hand_currents_get_frame(int id);
    static ModbusFrame build_hand_pressure_get_frame(int id);
    //步进电机
    static ModbusFrame build_stepper_current_pos_get(int id);
    static ModbusFrame build_stepper_total_travel_get(int id);
    static ModbusFrame build_stepper_total_travel_set(int id, int val);
    static ModbusFrame build_stepper_target_pos(int id, int target);
    static ModbusFrame build_stepper_turn_degree(int id, uint16_t direction);
    static ModbusFrame build_stepper_turn_center(int id, uint16_t val);
    static ModbusFrame build_stepper_limit_get(int id);
    static ModbusFrame build_stepper_limit_set(int id, uint16_t val);
    static ModbusFrame build_stepper_freq_get(int id);
    static ModbusFrame build_stepper_freq_set(int id, uint16_t val);
    static ModbusFrame build_stepper_address_get(int id);
    static ModbusFrame build_stepper_address_set(int id, uint16_t addr);
    static ModbusFrame build_stepper_update(int id);
    
    //电池
    static ModbusFrame build_battery_voltage_get_frame(int id);
    static ModbusFrame build_battery_current_get_frame(int id);
    static ModbusFrame build_battery_temperature_get_frame(int id);
    static ModbusFrame build_battery_SOH_get_frame(int id);
    static ModbusFrame build_battery_SOC_get_frame(int id);
    static ModbusFrame build_stm32_reset_frame(int id);
    static ModbusFrame build_mcu_restart_frame(int id);

    //超声波
    static ModbusFrame build_stm32_ultrasonic_enable_frame(int id, uint16_t enable);

    // 电机状态上报
    static ModbusFrame build_motor_state_reporting_frame(int id, uint16_t reg_addr, int enable);

};

class ModbusParser {
public:
    // static void parse_motor_speed_value_response(const ModbusFrame& frame, int16_t *speed);
    // static void parse_motor_error_code_response(const ModbusFrame& frame, uint16_t *error_code);
    // static void parse_motor_servo_status_response(const ModbusFrame& frame, uint8_t *status);
    //只解析一个或多个寄存器的情况，返回寄存器值序列（每个寄存器一个int16）
    static std::vector<int16_t> parse_modbus_response(const ModbusFrame& frame);
};

void print_hex(const uint8_t *p, size_t n);


