#include "robot_unit/robot_hand.hpp"
#include "modbus.h"
#include "robot_hand.hpp"
#include <algorithm>
#include <cstdio>
#include <utility>

namespace unit {

uint8_t RobotHand::hand_to_channel(int hand_side) const {
        if (hand_side == LEFT_HAND) {
            return Left_arm;   // 左手挂在左臂那块板上，走 Left_arm 通道
        } else if (hand_side == RIGHT_HAND) {
            return Right_arm;  // 右手挂在右臂那块板上，走 Right_arm 通道
        } else {
            return 0;
        }
    }
    uint8_t RobotHand::hand_to_device_id(int hand_side) const {
        if (hand_side == LEFT_HAND) {
            return LEFT_HAND_ID;   // 在 modbus_reg.h 中定义，通常是 0x02
        } else if (hand_side == RIGHT_HAND) {
            return RIGHT_HAND_ID;  // 在 modbus_reg.h 中定义，通常是 0x01
        } else {
            return 0;              // 非法，后面 build_modbus_rtu_* 会失败
        }
    }

    void RobotHand::set_joint_targets(int hand_side, const std::vector<uint16_t>& positions, const std::vector<uint16_t>& speeds) {
        if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when set hand joint positions\n");
            return;
        }
        if (positions.size() != speeds.size() || positions.size() != HAND_JOINTS_COUNT) {
            std::perror("RobotHand::set_joint_targets invalid input size\n");
            return;
        }

        const uint8_t channel = hand_to_channel(hand_side);
        const uint8_t dev_id = hand_to_device_id(hand_side);
        if (channel == 0 || dev_id == 0) {
            std::perror("RobotHand::set_joint_targets invalid hand_side\n");
            return;
        }
        std::vector<uint16_t> targets{};
        targets.reserve(positions.size() + speeds.size());
        targets.insert(targets.end(), std::make_move_iterator(positions.begin()), 
                                    std::make_move_iterator(positions.end()));
        targets.insert(targets.end(), std::make_move_iterator(speeds.begin()), 
                                    std::make_move_iterator(speeds.end()));
        // 填充目标位置寄存器块
        auto frame = ModbusBuilder::build_hand_target_set_frame(dev_id, targets);
        udp::frame_t udp_frame;
        udp::UdpTransport::pack_udp_frame(channel, frame.buf.get(), frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        std::printf("RobotHand::set joint target\n");
        print_hex(udp_frame.buf.get(), udp_frame.len);
    }

    void RobotHand::query_joint_positions(int hand_side) {
        if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when query hand joint positions\n");
            return;
        }
        const uint8_t channel = hand_to_channel(hand_side);
        const uint8_t dev_id = hand_to_device_id(hand_side);
        if (channel == 0 || dev_id == 0) {
            std::perror("RobotHand::query_joint_positions invalid hand_side\n");
            return;
        }
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_hand_position_get_frame(dev_id);
        udp::UdpTransport::pack_udp_frame(channel, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);
    }
    void RobotHand::query_joint_speeds(int hand_side) {
        if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when query hand joint speeds\n");
            return;
        }
        const uint8_t channel = hand_to_channel(hand_side);
        const uint8_t dev_id = hand_to_device_id(hand_side);
        if (channel == 0 || dev_id == 0) {
            std::perror("RobotHand::query_joint_speeds invalid hand_side\n");
            return;
        }
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_hand_speed_get_frame(dev_id);
        udp::UdpTransport::pack_udp_frame(channel, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);
    }
    void RobotHand::query_joint_voltages(int hand_side) {
        if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when query hand joint voltages\n");
            return;
        }
        const uint8_t channel = hand_to_channel(hand_side);
        const uint8_t dev_id = hand_to_device_id(hand_side);
        if (channel == 0 || dev_id == 0) {
            std::perror("RobotHand::query_joint_voltages invalid hand_side\n");
            return;
        }
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_hand_voltages_get_frame(dev_id);
        udp::UdpTransport::pack_udp_frame(channel, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);

        return;
    }
    void RobotHand::query_joint_loads(int hand_side){
        if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when query hand joint loads\n");
            return;
        }
        const uint8_t channel = hand_to_channel(hand_side);
        const uint8_t dev_id = hand_to_device_id(hand_side);
        if (channel == 0 || dev_id == 0) {
            std::perror("RobotHand::query_joint_loads invalid hand_side\n");
            return;
        }
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_hand_loads_get_frame(dev_id);
        udp::UdpTransport::pack_udp_frame(channel, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);

        return;
    }
    void RobotHand::query_joint_temperature(int hand_side){
        if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when query hand joint temperature\n");
            return;
        }
        const uint8_t channel = hand_to_channel(hand_side);
        const uint8_t dev_id = hand_to_device_id(hand_side);
        if (channel == 0 || dev_id == 0) {
            std::perror("RobotHand::query_joint_temperature invalid hand_side\n");
            return;
        }
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_hand_temperature_get_frame(dev_id);
        udp::UdpTransport::pack_udp_frame(channel, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);

        return;
    }
    void RobotHand::query_joint_error_flags(int hand_side){
        if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when query hand joint error flags\n");
            return;
        }
        const uint8_t channel = hand_to_channel(hand_side);
        const uint8_t dev_id = hand_to_device_id(hand_side);
        if (channel == 0 || dev_id == 0) {
            std::perror("RobotHand::query_joint_error_flags invalid hand_side\n");
            return;
        }
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_hand_error_flags_get_frame(dev_id);
        udp::UdpTransport::pack_udp_frame(channel, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);

        return;
    }
    void RobotHand::query_joint_move_flags(int hand_side) {
        if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when query hand joint move flags\n");
            return;
        }
        const uint8_t channel = hand_to_channel(hand_side);
        const uint8_t dev_id = hand_to_device_id(hand_side);
        if (channel == 0 || dev_id == 0) {
            std::perror("RobotHand::query_joint_move_flags invalid hand_side\n");
            return;
        }
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_hand_move_flags_get_frame(dev_id);
        udp::UdpTransport::pack_udp_frame(channel, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);

        return;
    }
    void RobotHand::query_joint_currents(int hand_side){
        if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when query hand joint currents\n");
            return;
        }
        const uint8_t channel = hand_to_channel(hand_side);
        const uint8_t dev_id = hand_to_device_id(hand_side);
        if (channel == 0 || dev_id == 0) {
            std::perror("RobotHand::query_joint_currents invalid hand_side\n");
            return;
        }
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_hand_currents_get_frame(dev_id);
        udp::UdpTransport::pack_udp_frame(channel, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);

        return;
    }
    void RobotHand::query_joint_pressure(int hand_side){
        if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when query hand joint pressures\n");
            return;
        }
        const uint8_t channel = hand_to_channel(hand_side);
        const uint8_t dev_id = hand_to_device_id(hand_side);
        if (channel == 0 || dev_id == 0) {
            std::perror("RobotHand::query_joint_pressures invalid hand_side\n");
            return;
        }
        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_hand_pressure_get_frame(dev_id);
        udp::UdpTransport::pack_udp_frame(channel, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        // print_hex(udp_frame.buf.get(), udp_frame.len);

        return;
    }
    void RobotHand::query_all_states(int hand_side) {
        query_joint_positions(hand_side);
        query_joint_speeds(hand_side);
        query_joint_loads(hand_side);
        query_joint_voltages(hand_side);
        query_joint_temperature(hand_side);
        query_joint_error_flags(hand_side);
        query_joint_move_flags(hand_side);
        query_joint_pressure(hand_side);
        // query_joint_pressures(hand_side);
    }

    bool RobotHand::get_cached_positions(int hand_side, std::array<uint16_t, HAND_JOINTS_COUNT>& positions) const {
        std::lock_guard<std::mutex> lock(state_mutex_);
        const HandState& state = (hand_side == LEFT_HAND) ? left_state_ : right_state_;
        if ((state.update_flags[0] & 0x01) == 0) {
            return false;
        }
        for (size_t i = 0; i < HAND_JOINTS_COUNT; ++i) {
            positions[i] = state.joints[i].positions;
        }
        return true;
    }

    void RobotHand::set_hand_state_callback(HandStateCallback cb) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        state_callback_ = std::move(cb);
    }
    
    template<std::size_t N>
    void copy_regs_to_array(std::array<uint16_t, N>& dst,
                            const uint16_t* src,
                            std::size_t reg_count)
    {
        const std::size_t n = std::min<std::size_t>(N, reg_count);
        for (std::size_t i = 0; i < n; ++i) {
            dst[i] = src[i];
        }
    }

    // ======= on_modbus_read 实现 =======
    void RobotHand::on_modbus_read(uint8_t channel, uint16_t reg, uint8_t device_id, const std::vector<int16_t>& values) {
        int hand_side = -1;
        if (device_id == LEFT_HAND_ID) {
            hand_side = LEFT_HAND;
        } else if (device_id == RIGHT_HAND_ID) {
            hand_side = RIGHT_HAND;
        } else {
            // 不是灵巧手的设备，直接忽略
            return;
        }

        if (reg != PRESSURE_ADDR && values.size() < HAND_JOINTS_COUNT) {
            std::perror("RobotHand::on_modbus_read value size error\n");
            return;
        }

        HandState* state = nullptr;
        bool should_notify = false;
        {
            std::lock_guard<std::mutex> lock(state_mutex_);
            state = (hand_side == LEFT_HAND) ? &left_state_ : &right_state_;

            // 更新时间戳
            state->stamp = std::chrono::steady_clock::now();

            // 根据 start_reg 判断这批寄存器是什么
            if (reg == POS_ACT_ADDR) {
                // 位置反馈
                for (std::size_t i = 0; i < HAND_JOINTS_COUNT; ++i) {
                    state->joints[i].positions = values.at(i);
                }
                state->update_flags[0] |= 0x01;
                should_notify = true;
            } else if (reg == SPEED_ACT_ADDR) {
                for (std::size_t i = 0; i < HAND_JOINTS_COUNT; ++i) {
                    state->joints[i].speeds = values.at(i);
                }
                state->update_flags[0] |= 0x02;
            } else if (reg == LOAD_ACT_ADDR) {
                for (std::size_t i = 0; i < HAND_JOINTS_COUNT; ++i) {
                    state->joints[i].loads = values[i];
                }
                state->update_flags[0] |= 0x04;
            } else if (reg == VOLTAGE_ACT_ADDR) {
                for (std::size_t i = 0; i < HAND_JOINTS_COUNT; ++i) {
                    state->joints[i].voltages = values.at(i);
                }
                state->update_flags[0] |= 0x08;
            } else if (reg == TEMPER_ACT_ADDR) {
                for (std::size_t i = 0; i < HAND_JOINTS_COUNT; ++i) {
                    state->joints[i].temperatures = values.at(i);
                }
                state->update_flags[0] |= 0x10;
            } else if (reg == CURRENT_ACT_ADDR) {
                for (std::size_t i = 0; i < HAND_JOINTS_COUNT; ++i) {
                    state->joints[i].currents = values.at(i);
                }
                state->update_flags[0] |= 0x20;
            } else if (reg == ERROR_FLAG_ADDR) {
                for (std::size_t i = 0; i < HAND_JOINTS_COUNT; ++i) {
                    state->joints[i].error_flags = values.at(i);
                }
                state->update_flags[0] |= 0x40;
            } else if (reg == MOVE_FLAG_ADDR) {
                for (std::size_t i = 0; i < HAND_JOINTS_COUNT; ++i) {
                    state->joints[i].move_flags = values.at(i);
                }
                state->update_flags[0] |= 0x80;
            } else if (reg == PRESSURE_ADDR) {
                // 压力寄存器长度为 4（PRESSURE_ADDR_LEN），只覆盖前几个关节
                const std::size_t n = std::min<std::size_t>(HAND_JOINTS_COUNT, values.size());
                for (std::size_t i = 0; i < n; ++i) {
                    state->joints[i].pressures = values.at(i);
                }
            } else {
                // 其它寄存器（可能是升级之类），暂不处理
            }
        }

        if (state->complete()) {
            should_notify = true;
        }

        if (should_notify) {
            // 有回调的话，把最新快照推给上层（注意：这里用拷贝，避免锁争用）
            HandStateCallback cb;
            HandState snapshot;
            {
                std::lock_guard<std::mutex> lock(state_mutex_);
                cb = state_callback_;
                if (!cb) {
                    return;
                }
                snapshot = (hand_side == LEFT_HAND) ? left_state_ : right_state_;
            }
            cb(hand_side, snapshot);
        }
    }

    void RobotHand::open_hand(int hand_side, uint16_t speed) {
        std::vector<uint16_t> pos(HAND_JOINTS_COUNT, 0);
        std::vector<uint16_t> speeds(HAND_JOINTS_COUNT, speed);
        if (hand_side == LEFT_HAND) {
            pos = std::vector<uint16_t>{700, 700, 700, 700, 700, 1100, 2000, 2000, 500};
        } else if (hand_side == RIGHT_HAND) {
            //pos = std::vector<uint16_t>{3400, 700, 700, 3400, 3400, 1100, 2000, 2000, 500};
            pos = std::vector<uint16_t>{3400, 700, 700, 3400, 3400, 1100, 2000, 2000, 500};
        }
        set_joint_targets(hand_side, pos, speeds);
        return;
    }

    void RobotHand::make_fist(int hand_side, uint16_t speed) {
        std::vector<uint16_t> pos(HAND_JOINTS_COUNT, 0);
        std::vector<uint16_t> speeds(HAND_JOINTS_COUNT, speed);
        if (hand_side == LEFT_HAND) {
            pos = std::vector<uint16_t>{2000, 2800, 3400, 3000, 2200, 1100, 2000, 2000, 500};
        } else if (hand_side == RIGHT_HAND) {
            pos = std::vector<uint16_t>{2400, 2800, 3400, 1100, 1900, 1100, 2000, 2000, 500};
        }
        set_joint_targets(hand_side, pos, speeds);
        return;
    }

    void RobotHand::make_scissors(int hand_side, uint16_t speed) {
        std::vector<uint16_t> pos(HAND_JOINTS_COUNT, 0);
        std::vector<uint16_t> speeds(HAND_JOINTS_COUNT, speed);
        if (hand_side == LEFT_HAND) {
            pos = std::vector<uint16_t>{2000, 2800, 700, 700, 2200, 1100, 2000, 2000, 500};
        } else if (hand_side == RIGHT_HAND) {
            pos = std::vector<uint16_t>{2400, 2800, 700, 3400, 1900, 1100, 2000, 2000, 500};
        }
         set_joint_targets(hand_side, pos, speeds);
        return;
    }

    void RobotHand::make_ok(int hand_side, uint16_t speed) {
        std::vector<uint16_t> pos(HAND_JOINTS_COUNT, 0);
        std::vector<uint16_t> speeds(HAND_JOINTS_COUNT, speed);
        if (hand_side == LEFT_HAND) {
            pos = std::vector<uint16_t>{700, 700, 700, 3000, 2200, 1100, 2000, 2000, 500};
        } else if (hand_side == RIGHT_HAND) {
            pos = std::vector<uint16_t>{3400, 700, 700, 1100, 1900, 1100, 2000, 2000, 500};
        }
        set_joint_targets(hand_side, pos, speeds);
    }

    void RobotHand::welcome_pose() {
        std::thread([this](){
            const uint16_t speed = 2000;
            const int hand_side = RIGHT_HAND;
            for (int i = 0; i < 3; ++i) {
                this->open_hand(hand_side, speed);
                std::this_thread::sleep_for(std::chrono::milliseconds(350));
                this->make_fist(hand_side, speed);
                std::this_thread::sleep_for(std::chrono::milliseconds(350));
            } 
        }).detach();
    }

    void RobotHand::control_rotate_wrist(int hand_side, uint32_t speed) {
        std::vector<uint16_t> pos(HAND_JOINTS_COUNT, 0);
        std::vector<uint16_t> speeds(HAND_JOINTS_COUNT, speed);
        if (hand_side == LEFT_HAND) {
            pos = std::vector<uint16_t>{700, 700, 700, 700, 700, 1100, 2000, 2000, 500};
        } else if (hand_side == RIGHT_HAND) {
            pos = std::vector<uint16_t>{3400, 700, 700, 3400, 3400, 1100, 2000, 2000, 500};
        }
        set_joint_targets(hand_side, pos, speeds);
        return;
    }

    void RobotHand::control_hand_with_positions(int hand_side, const std::vector<uint16_t>& positions, uint32_t speed) {
        if (positions.size() != HAND_JOINTS_COUNT) {
            std::perror("RobotHand::control_hand_with_positions: positions size must be HAND_JOINTS_COUNT (9)\n");
            return;
        }
        std::vector<uint16_t> speeds(HAND_JOINTS_COUNT, speed);
        set_joint_targets(hand_side, positions, speeds);
        return;
    }

    void RobotHand::enable_hand_state_reporting(uint8_t left_right, int on_off) {
        const uint8_t* joints = nullptr;
        int channel = 0x0;

        if (!udp_transport_->is_valid()) {
            std::perror("UdpTransport is not valid when enable hand state reporting\n");
            return;
        }
        std::printf("[RobotHand]:try to switch hand state reporting on\n");

        if (left_right == LEFT_HAND) {
            //joints = Left_Arm_Joints;
            //channel = Left_hand;
            udp::frame_t udp_frame;
            auto motor = ModbusBuilder::build_motor_state_reporting_frame(1, LEFT_HAND_PUSH_ENABLE, on_off);
            //print_hex(motor.buf.get(), motor.len);
            udp::UdpTransport::pack_udp_frame(Normal, motor.buf.get(), motor.len, udp_frame);
            udp_transport_->send_udp_frame(udp_frame, 1);
            //print_hex(udp_frame.buf.get(), udp_frame.len);
            /*for (size_t i = 0; i < ARM_JOINTS_COUNT; ++i) {
                udp::frame_t udp_frame;
                auto motor = ModbusBuilder::build_motor_state_reporting_frame(joints[i], LEFT_ARM_MOTOR_PUSH_ENABLE, on_off);
                print_hex(motor.buf.get(), motor.len);
                udp::UdpTransport::pack_udp_frame(Normal, motor.buf.get(), motor.len, udp_frame);
                udp_transport_->send_udp_frame(udp_frame, 1);
                print_hex(udp_frame.buf.get(), udp_frame.len);
            }*/
        } else if (left_right == RIGHT_HAND) {
            //joints = Right_Arm_Joints;
            //channel = Right_hand;
            udp::frame_t udp_frame;
            auto motor = ModbusBuilder::build_motor_state_reporting_frame(1, RIGHT_HAND_PUSH_ENABLE, on_off);
            //print_hex(motor.buf.get(), motor.len);
            udp::UdpTransport::pack_udp_frame(Normal, motor.buf.get(), motor.len, udp_frame);
            udp_transport_->send_udp_frame(udp_frame, 1);
            //print_hex(udp_frame.buf.get(), udp_frame.len);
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

    void RobotHand::deal_upload_value(int side, const std::vector<int16_t>& raw_val) {
        if (raw_val.empty()) {
            return;
        }

        std::lock_guard<std::mutex> lock(state_mutex_);

        // 判断是左手还是右手
        HandState* state = nullptr;

        if (side == LEFT_HAND) {
            state = &left_state_;
        } else if (side == RIGHT_HAND) {
            state = &right_state_;
        } else {
            return;
        }

        if (raw_val.size() < TOTAL_REGS) {
            std::printf("[RobotHand]: data is not enough, got %zu, need %d\n", raw_val.size(), TOTAL_REGS);
            return; // 数据不足
        }

        // 解析数据：按参数类型顺序存储（先所有关节位置，再所有关节速度...）
        for (int joint_idx = 0; joint_idx < JOINT_COUNT; joint_idx++) {
            // 位置：索引 0-8
            state->joints[joint_idx].positions = static_cast<uint16_t>(raw_val[joint_idx]);
            state->update_flags[joint_idx] |= 0x01;
            
            // 速度：索引 9-17
            state->joints[joint_idx].speeds = static_cast<uint16_t>(raw_val[joint_idx + JOINT_COUNT]);
            state->update_flags[joint_idx] |= 0x02;
            
            // // 负载：索引 18-26
            // state->joints[joint_idx].loads = static_cast<uint16_t>(raw_val[joint_idx + JOINT_COUNT * 2]);
            // state->update_flags[joint_idx] |= 0x04;
            
            // // 电压：索引 27-35
            // state->joints[joint_idx].voltages = static_cast<uint16_t>(raw_val[joint_idx + JOINT_COUNT * 3]);
            // state->update_flags[joint_idx] |= 0x08;
            
            // // 温度：索引 36-44
            // state->joints[joint_idx].temperatures = static_cast<uint16_t>(raw_val[joint_idx + JOINT_COUNT * 4]);
            // state->update_flags[joint_idx] |= 0x10;
            
            // // 错误标志：索引 45-53
            // state->joints[joint_idx].error_flags = static_cast<uint16_t>(raw_val[joint_idx + JOINT_COUNT * 5]);
            // state->update_flags[joint_idx] |= 0x20;
            
            // // 移动标志：索引 54-62
            // state->joints[joint_idx].move_flags = static_cast<uint16_t>(raw_val[joint_idx + JOINT_COUNT * 6]);
            // state->update_flags[joint_idx] |= 0x40;
            
            // // 电流：索引 63-71
            // state->joints[joint_idx].currents = static_cast<uint16_t>(raw_val[joint_idx + JOINT_COUNT * 7]);
            // state->update_flags[joint_idx] |= 0x80;
        }

        // 更新时间戳
        state->stamp = std::chrono::steady_clock::now();

        // 调用回调函数
        if (state_callback_ && state->complete()) {
            state_callback_(side, *state);
            state->reset();
        }
    }

    // void RobotHand::switch_servo_mode(int left_right, int on_off) {
    //     const uint8_t* joints = nullptr;
    //     int channel = 0x0;

    //     if (!udp_transport_->is_valid()) {
    //         std::perror("UdpTransport is not valid when switch arm motor servo\n");
    //         return;
    //     }

    //     if (left_right == LEFT_HAND) {
    //         //joints = Left_Hand_Joints;
    //         channel = hand_to_channel(hand_side);
    //         udp::frame_t udp_frame;
    //         auto motor = ModbusBuilder::build_motor_servo_frame(LEFT_HAND_ID, on_off);
    //         if (!motor.buf) {
    //             std::perror("modbus frame pack failed when enable servo");
    //             return;
    //         }
    //         print_hex(motor.buf.get(), motor.len);
    //         udp::UdpTransport::pack_udp_frame(channel, motor.buf.get(), motor.len, udp_frame);
    //         udp_transport_->send_udp_frame(udp_frame, 1);
    //         print_hex(udp_frame.buf.get(), udp_frame.len);
    //     } else if (left_right == RIGHT_HAND) {
    //         //joints = Right_Hand_Joints;
    //         channel = hand_to_channel(hand_side);
    //         udp::frame_t udp_frame;
    //         auto motor = ModbusBuilder::build_motor_servo_frame(RIGHT_HAND_ID, on_off);
    //         if (!motor.buf) {
    //             std::perror("modbus frame pack failed when enable servo");
    //             return;
    //         }
    //         print_hex(motor.buf.get(), motor.len);
    //         udp::UdpTransport::pack_udp_frame(channel, motor.buf.get(), motor.len, udp_frame);
    //         udp_transport_->send_udp_frame(udp_frame, 1);
    //         print_hex(udp_frame.buf.get(), udp_frame.len);
    //     } else {
    //         return;
    //     }

        //for (size_t i = 0; i < HAND_JOINTS_COUNT; ++i) {
            // udp::frame_t udp_frame;
            // auto motor = ModbusBuilder::build_motor_servo_frame(joints[i], on_off);
            // if (!motor.buf) {
            //     std::perror("modbus frame pack failed when enable servo");
            //     return;
            // }
            // print_hex(motor.buf.get(), motor.len);
            // udp::UdpTransport::pack_udp_frame(channel, motor.buf.get(), motor.len, udp_frame);
            // udp_transport_->send_udp_frame(udp_frame, 1);
            // print_hex(udp_frame.buf.get(), udp_frame.len);
        //}
    //}

} // namespace unit
