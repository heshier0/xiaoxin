#include <cstdint>
#include <iostream>
#include <memory>
#include <cstring>
#include <iomanip>
#include <vector>

#include "modbus.h"
#include "modbus_reg.h"


// 计算Modbus crc16 低字节在前 高字节在后
static uint16_t modbus_crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int j = 0; j < 8; ++j) {
            if (crc & 0x0001) {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc = (crc >> 1);
            }              
        }
    }
    return crc;
}

/**
 * 生成 Modbus RTU 写保持寄存器报文。
 * @param dev_addr   设备地址（1..247）
 * @param reg_addr   起始寄存器地址（0..0xFFFF）
 * @param data       写入的数据字节流（大端序：每个寄存器高字节在前、低字节在后）
 * @param data_len   数据长度（字节）。=2 -> 0x06；>2 且偶数 -> 0x10
 * @param out_frame  输出：完整 RTU 帧（需调用者 free(out_frame->buf)）
 * @return           true 成功；false 失败（参数不合法）
 */
bool build_modbus_rtu_write(uint8_t dev_addr,
                            uint16_t reg_addr,
                            const uint8_t *data,
                            size_t data_len,
                            ModbusFrame *out_frame) {
    if (!out_frame) {
        return false;
    }

    out_frame->buf = NULL;
    out_frame->len = 0;

    // 基本校验
    if (dev_addr == 0 || dev_addr > 247) {
        fprintf(stderr, "invalid dev_addr: %u\n", dev_addr);
        return false;
    }

    if (!data || data_len == 0) {
        fprintf(stderr, "invalid data/data_len\n");
        return false;
    }

    uint8_t func = 0;
    size_t pdu_len = 0;  // 功能码后的 PDU 长度（不含地址、功能码与 CRC）

    // 决定功能码与 PDU 结构
    if (data_len == 2) {
        // 写单寄存器 0x06
        func = 0x06;
        // PDU: reg_addr_hi reg_addr_lo value_hi value_lo
        pdu_len = 4;
    } else {
        // 必须是偶数，且寄存器数量 <= 123
        if (data_len % 2 != 0) {
            fprintf(stderr, "data_len must be even for multi-register write\n");
            return false;
        }
        size_t reg_qty = data_len / 2;
        if (reg_qty == 0 || reg_qty > 123) {
            fprintf(stderr, "register quantity out of range (1..123)\n");
            return false;
        }
        func = 0x10; // 写多个寄存器
        // PDU: reg_addr_hi reg_addr_lo qty_hi qty_lo byte_count data...
        pdu_len = 5 + data_len; // 2(地址) + 2(数量) + 1(字节数) + data_len
    }

    // RTU 帧总长度：1(地址) + 1(功能码) + pdu_len + 2(CRC)
    size_t frame_len = 2 + pdu_len + 2;
    out_frame->buf = std::make_unique<uint8_t[]>(frame_len);
    if (!out_frame->buf) {
        std::cerr << "Failed to allocate memory for Modbus frame" << std::endl;
        return false;
    }
    uint8_t *frame = out_frame->buf.get();

    size_t idx = 0;
    frame[idx++] = dev_addr;
    frame[idx++] = func;

    if (func == 0x06) {
        // PDU: 起始寄存器地址
        frame[idx++] = (uint8_t)((reg_addr >> 8) & 0xFF);
        frame[idx++] = (uint8_t)( reg_addr       & 0xFF);
        // 写入 2 字节值（高字节在前、低字节在后）
        frame[idx++] = data[0];
        frame[idx++] = data[1];
    } else { // 0x10
        size_t reg_qty = data_len / 2;
        frame[idx++] = (uint8_t)((reg_addr >> 8) & 0xFF);
        frame[idx++] = (uint8_t)( reg_addr       & 0xFF);
        frame[idx++] = (uint8_t)((reg_qty >> 8) & 0xFF);
        frame[idx++] = (uint8_t)( reg_qty       & 0xFF);
        frame[idx++] = (uint8_t)(data_len); // byte count
        memcpy(&frame[idx], data, data_len);
        idx += data_len;
    }

    // 计算并附加 CRC（低字节在前，高字节在后）
    uint16_t crc = modbus_crc16(frame, idx);
    frame[idx++] = (uint8_t)(crc & 0xFF);        // CRC Lo
    frame[idx++] = (uint8_t)((crc >> 8) & 0xFF); // CRC Hi

    out_frame->len = idx;

    return true;
}

/* 便捷函数：写单寄存器（0x06），value 为 16 位，自动按大端存放 */
bool build_modbus_rtu_write_single(uint8_t dev_addr,
                                   uint16_t reg_addr,
                                   uint16_t value,
                                   ModbusFrame *out_frame) {
    uint8_t be[2] = { (uint8_t)((value >> 8) & 0xFF), (uint8_t)(value & 0xFF) };
    return build_modbus_rtu_write(dev_addr, reg_addr, be, sizeof(be), out_frame);
}

/**
 * 生成 Modbus RTU 读保持寄存器报文。
 * @param dev_addr   设备地址（1..247）
 * @param reg_addr   起始寄存器地址（0..0xFFFF）
 * @param reg_qty    读取寄存器数量（1..125）
 * @param out_frame  输出：完整 RTU 帧（需调用者 free(out_frame->buf)）
 * @return           true 成功；false 失败（参数不合法）
 */
bool build_modbus_rtu_read(uint8_t dev_addr,
                           uint16_t reg_addr,
                           uint16_t reg_qty,
                           ModbusFrame *out_frame) {
    if (!out_frame) return false;
    out_frame->buf = NULL;
    out_frame->len = 0;
    if (dev_addr == 0 || dev_addr > 247) return false;
    if (reg_qty == 0 || reg_qty > 125) return false;
    // RTU帧: 地址 功能码 起始地址(2) 数量(2) CRC(2)
    size_t frame_len = 8;
    out_frame->buf = std::make_unique<uint8_t[]>(frame_len);
    if (!out_frame->buf) {
        std::cerr << "Failed to allocate memory for Modbus read frame" << std::endl;
        return false;
    }
    uint8_t *frame = out_frame->buf.get();
    size_t idx = 0;
    frame[idx++] = dev_addr;
    frame[idx++] = 0x03; // 读保持寄存器
    frame[idx++] = (uint8_t)((reg_addr >> 8) & 0xFF);
    frame[idx++] = (uint8_t)(reg_addr & 0xFF);
    frame[idx++] = (uint8_t)((reg_qty >> 8) & 0xFF);
    frame[idx++] = (uint8_t)(reg_qty & 0xFF);
    uint16_t crc = modbus_crc16(frame, idx);
    frame[idx++] = (uint8_t)(crc & 0xFF);
    frame[idx++] = (uint8_t)((crc >> 8) & 0xFF);
    out_frame->len = idx;
    return true;
}

/* 便捷函数：读单寄存器（0x03），自动数量为1 */
bool build_modbus_rtu_read_single(uint8_t dev_addr,
                                  uint16_t reg_addr,
                                  ModbusFrame *out_frame) {
    return build_modbus_rtu_read(dev_addr, reg_addr, 1, out_frame);
}

//电机modbus数据封装 读设备ID
ModbusFrame ModbusBuilder::build_motor_device_id_frame(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read_single(id, DEVICE_ID, &frame);
    return frame;
}
//电机modbus数据封装 读速度值
ModbusFrame ModbusBuilder::build_motor_speed_value_frame(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read_single(id, TARGET_SPEED, &frame);
    return frame;
}
//电机modbus数据封装 读故障码
ModbusFrame ModbusBuilder::build_motor_error_code_frame(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read_single(id, FAULT_CODE, &frame);
    return frame;
}
//电机modbus数据封装 读使能状态
ModbusFrame ModbusBuilder::build_motor_servo_state_frame(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read_single(id, SERVO_STATUS, &frame);
    return frame;
}
//电机modbus数据封装 读温度
ModbusFrame ModbusBuilder::build_motor_temperature_frame(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read_single(id, MOTOR_TEMP, &frame);
    return frame;
}
//电机modbus数据封装 读运行状态
ModbusFrame ModbusBuilder::build_motor_run_state_frame(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read_single(id, RUNNING_STATUS, &frame);
    return frame;
}

//电机modbus数据封装 读位置值
ModbusFrame ModbusBuilder::build_motor_position_value_frame(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read(id, ENCODER1_POS_H, 4, &frame);
    return frame;
}

//机械臂modbus数据封装 设置角度
ModbusFrame ModbusBuilder::build_motor_angle_frame(int id, int angle) {
    int pos = 0;

    //pos = -(32768 / 360) * (angle * 100);
    pos = -(32768 * angle * 100) / 360;  // 先乘后除
    if (pos < -134217728 || pos > 134217728) {
        std::printf("ModbusBuilder: set motor[%d] target position %d exceed\n", id, pos);
        pos = 0;
    }

    uint8_t reg_data[] = {
        static_cast<uint8_t>((pos >> 24) & 0xFF),
        static_cast<uint8_t>((pos >> 16) & 0xFF),
        static_cast<uint8_t>((pos >> 8) & 0xFF),
        static_cast<uint8_t>(pos & 0xFF)
    };
    ModbusFrame frame;
    build_modbus_rtu_write(id, TARGET_POS_H, reg_data, sizeof(reg_data), &frame);
    return frame;
}

//机械臂modbus数据封装，电机使能
ModbusFrame ModbusBuilder::build_motor_servo_frame(int id, int enable) {
    ModbusFrame frame;
    build_modbus_rtu_write_single(id, SERVO_STATUS, enable, &frame);
    return frame;
}

//电机modbus数据封装 电机状态上报
ModbusFrame ModbusBuilder::build_motor_state_reporting_frame(int id, uint16_t reg_addr, int enable) {
    ModbusFrame frame;
    build_modbus_rtu_write_single(id, reg_addr, enable, &frame);
    return frame;
}

ModbusFrame ModbusBuilder::build_motor_speed_mode_frame(int id, int enable) {
    ModbusFrame frame;
    build_modbus_rtu_write_single(id, SPEED_MODE, enable, &frame);
    return frame;
}

ModbusFrame ModbusBuilder::build_motor_speed_frame(int id, int16_t speed) {
    if (speed > 3000 || speed < -3000) {
        // 
        std::perror("Speed exceed when set motor speed");
        return ModbusFrame();
    }
    ModbusFrame frame;
    build_modbus_rtu_write_single(id, TARGET_SPEED, speed, &frame);
    return frame;
}

//灵巧手
ModbusFrame ModbusBuilder::build_hand_target_set_frame(int id, const std::vector<uint16_t>& targets) {
    int target_size = targets.size();
    if (target_size <= 0) {
        std::perror("targets size error when build hand target frame");
        return ModbusFrame();
    }

    ModbusFrame frame;
    std::vector<uint8_t> reg_data;
    reg_data.reserve(targets.size() * 2);
    // Modbus 寄存器按大端序，高字节在前
    for (uint16_t val : targets) {
        reg_data.push_back(static_cast<uint8_t>((val >> 8) & 0xFF));
        reg_data.push_back(static_cast<uint8_t>(val & 0xFF));
    }
    build_modbus_rtu_write(id, POS_SET_ADDR, reg_data.data(), reg_data.size(), &frame);
    return frame;
}
ModbusFrame ModbusBuilder::build_hand_position_get_frame(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read(id, POS_ACT_ADDR, POS_ADDR_LEN, &frame);
    return frame;
}
ModbusFrame ModbusBuilder::build_hand_speed_get_frame(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read(id, SPEED_ACT_ADDR, SPEED_ADDR_LEN, &frame);
    return frame;
}
ModbusFrame ModbusBuilder::build_hand_loads_get_frame(int id){
    ModbusFrame frame;
    build_modbus_rtu_read(id, LOAD_ACT_ADDR, LOAD_ADDR_LEN, &frame);
    return frame;
}
ModbusFrame ModbusBuilder::build_hand_voltages_get_frame(int id){
    ModbusFrame frame;
    build_modbus_rtu_read(id, VOLTAGE_ACT_ADDR, VOLTAGE_ADDR_LEN, &frame);
    return frame;
} 
ModbusFrame ModbusBuilder::build_hand_temperature_get_frame(int id){
    ModbusFrame frame;
    build_modbus_rtu_read(id, TEMPER_ACT_ADDR, TEMPER_ADDR_LEN, &frame);
    return frame;
}
ModbusFrame ModbusBuilder::build_hand_error_flags_get_frame(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read(id, ERROR_FLAG_ADDR, ERROR_FLAGS_LEN, &frame);
    return frame;
}
ModbusFrame ModbusBuilder::build_hand_move_flags_get_frame(int id){
    ModbusFrame frame;
    build_modbus_rtu_read(id, MOVE_FLAG_ADDR, MOVE_FLAGS_LEN, &frame);
    return frame;
}
ModbusFrame ModbusBuilder::build_hand_currents_get_frame(int id){
    ModbusFrame frame;
    build_modbus_rtu_read(id, CURRENT_ACT_ADDR, CURRENT_ADDR_LEN, &frame);
    return frame;
}
ModbusFrame ModbusBuilder::build_hand_pressure_get_frame(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read(id, PRESSURE_ADDR, PRESSURE_ADDR_LEN, &frame);
    return frame;
}

//步进电机
ModbusFrame ModbusBuilder::build_stepper_current_pos_get(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read(id, STEPPER_GET_CURRENT_POS_HIGH, 2, &frame);
    return frame;
}

ModbusFrame ModbusBuilder::build_stepper_total_travel_get(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read(id, STEPPER_TOTAL_TRAVEL_HIGH, 2, &frame);
    return frame;
}

ModbusFrame ModbusBuilder::build_stepper_total_travel_set(int id, int val) {
    ModbusFrame frame;
    uint8_t reg_data[] = {
        static_cast<uint8_t>((val >> 24) & 0xFF),
        static_cast<uint8_t>((val >> 16) & 0xFF),
        static_cast<uint8_t>((val >> 8) & 0xFF),
        static_cast<uint8_t>(val & 0xFF)
    };
    build_modbus_rtu_write(id, STEPPER_TOTAL_TRAVEL_HIGH, reg_data, sizeof(reg_data), &frame);

    return frame;
}

ModbusFrame ModbusBuilder::build_stepper_target_pos(int id, int target) {
    ModbusFrame frame;
    uint8_t reg_data[] = {
        static_cast<uint8_t>((target >> 24) & 0xFF),
        static_cast<uint8_t>((target >> 16) & 0xFF),
        static_cast<uint8_t>((target >> 8) & 0xFF),
        static_cast<uint8_t>(target & 0xFF)
    };
    build_modbus_rtu_write(id, STEPPER_SET_TARGET_POS_HIGH, reg_data, sizeof(reg_data), &frame);

    return frame;
}

ModbusFrame ModbusBuilder::build_stepper_turn_degree(int id, uint16_t direction) {
    if (direction != 0 && direction != 1)
     {
        std::perror("direction is invalid when Stepper turn degree");
        return ModbusFrame{};
    }
    ModbusFrame frame;
    build_modbus_rtu_write_single(id, STEPPER_ROTATE_1_DEGREE, direction, &frame);
    return frame;
}

ModbusFrame ModbusBuilder::build_stepper_turn_center(int id, uint16_t val) {
    if (val != 0 && val != 1)
    {
        std::perror("direction is invalid when Stepper return to home");
        return ModbusFrame{};
    }
    ModbusFrame frame;
    build_modbus_rtu_write_single(id, STEPPER_INIT_TO_HOME, val, &frame);
    return frame;
}

ModbusFrame ModbusBuilder::build_stepper_limit_get(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read_single(id, STEPPER_LIMIT_ENABLE_STATUS, &frame);
    return frame;
}

ModbusFrame ModbusBuilder::build_stepper_limit_set(int id, uint16_t val) {
    ModbusFrame frame;
    build_modbus_rtu_write_single(id, STEPPER_LIMIT_ENABLE_STATUS, val, &frame);
    return frame;
}

ModbusFrame ModbusBuilder::build_stepper_freq_get(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read_single(id, STEPPER_PULSE_FREQUENCY, &frame);
    return frame;
}

ModbusFrame ModbusBuilder::build_stepper_freq_set(int id, uint16_t val) {
    if (val < 200 || val > 2000) {
        std::perror("frequency value error when set Stepper freq");
        return ModbusFrame{};
    }
    ModbusFrame frame;
    build_modbus_rtu_write_single(id, STEPPER_PULSE_FREQUENCY, val, &frame);
    return frame;    
}

ModbusFrame ModbusBuilder::build_stepper_address_get(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read_single(id, STEPPER_SET_DEVICE_ADDRESS, &frame);
    return frame;
}

ModbusFrame ModbusBuilder::build_stepper_address_set(int id, uint16_t addr) {
    if (addr < 1 || addr > 127) {
        std::perror("address error when set Stepper id");
        return ModbusFrame{};
    }
    ModbusFrame frame;
    build_modbus_rtu_write_single(id, STEPPER_SET_DEVICE_ADDRESS, addr, &frame);
    return frame;    
}

ModbusFrame ModbusBuilder::build_stepper_update(int id) {
    ModbusFrame frame;
    build_modbus_rtu_write_single(id, 0x0010, 0x0005, &frame);
    return frame;    
}

ModbusFrame ModbusBuilder::build_battery_voltage_get_frame(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read_single(id, BATTERY_VOLTAGE, &frame);
    return frame;
}
ModbusFrame ModbusBuilder::build_battery_current_get_frame(int id){
    ModbusFrame frame;
    build_modbus_rtu_read_single(id, BATTERY_CHARGE_CURRENT, &frame);
    return frame;
}
ModbusFrame ModbusBuilder::build_battery_temperature_get_frame(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read_single(id, BATTERY_BOARD_TEMP, &frame);
    return frame;
}
ModbusFrame ModbusBuilder::build_battery_SOH_get_frame(int id) {
    ModbusFrame frame;
    build_modbus_rtu_read_single(id, BATTERY_SOH, &frame);
    return frame;
}
ModbusFrame ModbusBuilder::build_battery_SOC_get_frame(int id){
    ModbusFrame frame;
    build_modbus_rtu_read_single(id, BATTERY_SOC, &frame);
    return frame;
}
ModbusFrame ModbusBuilder::build_stm32_reset_frame(int id) {
    ModbusFrame frame;
    build_modbus_rtu_write_single(0x01, 0x0010, 0x005, &frame);
    return frame;
}
ModbusFrame ModbusBuilder::build_mcu_restart_frame(int id) {
    ModbusFrame frame;
    // 01 06 00 87 00 01 + CRC：设备 0x01 向 0x0087 写 1
    build_modbus_rtu_write_single(static_cast<uint8_t>(id), MCU_RESTART, 0x0001, &frame);
    return frame;
}
ModbusFrame ModbusBuilder::build_stm32_ultrasonic_enable_frame(int id, uint16_t enable) {
    ModbusFrame frame;
    build_modbus_rtu_write_single(0x01, 0x003F, enable, &frame);
    return frame;
}


// void ModbusParser::parse_motor_speed_value_response(const ModbusFrame& frame, int16_t *speed) {
//     if (frame.len < 5 || !speed) {
//         return;
//     }
//     // 功能码应为0x03，字节计数应为2
//     if (frame.buf.get()[1] != 0x03 || frame.buf.get()[2] != 2) {
//         return;
//     }
//     // 提取速度值（大端序）
//     *speed = (int16_t)((frame.buf.get()[3] << 8) | frame.buf.get()[4]);
// }

// void ModbusParser::parse_motor_error_code_response(const ModbusFrame& frame, uint16_t *error_code) {
//     if (frame.len < 5 || !error_code) {
//         return;
//     }
//     // 功能码应为0x03，字节计数应为2
//     if (frame.buf.get()[1] != 0x03 || frame.buf.get()[2] != 2) {
//         return;
//     }
//     // 提取错误码（大端序）
//     *error_code = (uint16_t)((frame.buf.get()[3] << 8) | frame.buf.get()[4]);
// }

// void ModbusParser::parse_motor_servo_status_response(const ModbusFrame& frame, uint8_t *status) {
//     if (frame.len < 5 || !status) {
//         return;
//     }
//     // 功能码应为0x03，字节计数应为2
//     if (frame.buf.get()[1] != 0x03 || frame.buf.get()[2] != 2) {
//         return;
//     }
//     // 提取使能状态（大端序）
//     *status = frame.buf.get()[4];
// }


std::vector<int16_t> ModbusParser::parse_modbus_response(const ModbusFrame& frame) {
    std::vector<int16_t> values;

    // id + func_code + length
    if (frame.len < 3) {
        std::cerr << "[modbus] frame is not valid when parse modbus response" << std::endl;
        return values;
    }

    if (frame.buf.get()[1] != 0x03) {
        std::cerr << "[modbus] frame is not a modbus response" << std::endl;
        return values;
    }

    uint8_t byte_count = frame.buf.get()[2];
    if (byte_count == 0 || (3 + byte_count > frame.len) || (byte_count % 2 != 0)) {
        std::cerr << "[modbus] byte count mismatch! byte_count=" << static_cast<int>(byte_count) 
                  << ", expected frame.len>=" << (3 + byte_count) 
                  << ", actual frame.len=" << static_cast<int>(frame.len) 
                  << ", byte_count%2=" << (byte_count % 2) << std::endl;
        return values;
    }

    values.reserve(byte_count / 2);
    for (size_t i = 0; i < byte_count; i += 2) {
        int16_t val = static_cast<int16_t>((static_cast<uint16_t>(frame.buf.get()[3 + i]) << 8) |
                                           static_cast<uint16_t>(frame.buf.get()[3 + i + 1]));
        values.push_back(val);
    }

    return values; 
}


void print_hex(const uint8_t *p, size_t n) {
    for (size_t i = 0; i < n; ++i) {
        std::cout << std::hex << std::uppercase << std::setfill('0') << std::setw(2) << static_cast<int>(p[i]);
        if (i + 1 < n) std::cout << " ";
        else std::cout << std::endl;
    }
    std::cout << std::dec; // Reset to decimal
}

#if 0
int main(void) {
    // 示例1：写单寄存器 0x0001 = 0x1234，设备地址 0x01
    ModbusFrame f1;
    // if (build_modbus_rtu_write_single(0x01, 0x0001, 0x1234, &f1)) {
    //     printf("Write Single (0x06) frame: ");
    //     print_hex(f1.buf, f1.len);
    //     free(f1.buf);
    // }
    pack_arm_motor_angle_frame(101, 45, &f1);
    print_hex(f1.buf, f1.len);
    free(f1.buf);

    ModbusFrame f2;
    pack_arm_motor_angle_frame(101, -45, &f2);
    print_hex(f2.buf, f2.len);
    free(f2.buf);

    ModbusFrame f3;
    pack_arm_motor_servo_frame(101, 1, &f3);
    print_hex(f3.buf, f3.len);
    free(f3.buf);

    // 示例2：写多个寄存器，从 0x0010 开始写 3 个（共 6 字节：0x1122 0x3344 0x5566）
    // uint8_t data_multi[] = { 0x11,0x22, 0x33,0x44, 0x55,0x66 }; // 大端序
    // ModbusFrame f2;
    // if (build_modbus_rtu_write(0x0A, 0x0010, data_multi, sizeof(data_multi), &f2)) {
    //     printf("Write Multiple (0x10) frame: ");
    //     print_hex(f2.buf, f2.len);
    //     free(f2.buf);
    // }

    // 示例3：非法长度（奇数）演示
    // uint8_t bad[] = { 0xAA, 0xBB, 0xCC };
    // ModbusFrame f3;
    // if (!build_modbus_rtu_write(0x01, 0x0000, bad, sizeof(bad), &f3)) {
    //     printf("As expected: odd data_len rejected.\n");
    // }
    return 0;
}
#endif
