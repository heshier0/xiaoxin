#pragma once

#include "robot_unit/common.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <mutex>
#include <vector>

namespace unit {

class RobotHand : IRobotUnit {
public:
    using IRobotUnit::IRobotUnit;
    ~RobotHand() = default;

    // 数据格式：先所有关节的位置，再所有关节的速度，以此类推
    // 9个关节，每个关节8个参数
    static constexpr int JOINT_COUNT = 9;
    // static constexpr int PARAM_COUNT = 8;  // 位置、速度、负载、电压、温度、错误标志、移动标志、电流、压力
    static constexpr int PARAM_COUNT = 2;  // 位置、速度
    static constexpr int TOTAL_REGS = JOINT_COUNT * PARAM_COUNT;

    enum {
        LITTLE_FINGER = 0,
        RING_FINGER,
        MIDDLE_FINGER,
        INDEX_FINGER,
        THUMB,
        PALM,
        UP_WRIST,
        DOWN_WRIST,
        ROTATE_WRIST
    };

    struct HandJointState {
        uint16_t positions{0};
        uint16_t speeds{0};
        uint16_t loads{0};
        uint16_t voltages{0};
        uint16_t temperatures{0};
        uint16_t error_flags{0};
        uint16_t move_flags{0};
        uint16_t currents{0};
        uint16_t pressures{0};
    };

    struct HandState {
        std::array<HandJointState, HAND_JOINTS_COUNT> joints{};
        std::chrono::steady_clock::time_point stamp{};
        uint16_t update_flags[HAND_JOINTS_COUNT] = {0};
        bool positions_valid{false};

        bool has_cached_positions() const {
            return positions_valid;
        }

        void reset() {
            for (size_t i = 0; i < HAND_JOINTS_COUNT; ++i) {
                //joints[i] = HandJointState{};
                update_flags[i] = 0;
            }
        }

        bool complete() {
            for (size_t i = 0; i < HAND_JOINTS_COUNT; ++i) {
                // if ((update_flags[i] & 0xFF) != 0xFF) return false;
                if ((update_flags[i] & 0x03) != 0x03) return false;
            }
            return true;
        }
    };

    void set_joint_targets(int hand_side, const std::vector<uint16_t>& positions, const std::vector<uint16_t>& speeds);
    void query_joint_positions(int hand_side);
    void query_joint_speeds(int hand_side);
    void query_joint_loads(int hand_side);
    void query_joint_voltages(int hand_side);
    void query_joint_temperature(int hand_side);
    void query_joint_error_flags(int hand_side);
    void query_joint_move_flags(int hand_side);
    void query_joint_currents(int hand_side);
    void query_joint_pressure(int hand_side);
    void query_all_states(int hand_side);
    bool get_cached_positions(int hand_side, std::array<uint16_t, HAND_JOINTS_COUNT>& positions) const;

    using HandStateCallback = std::function<void(int hand_side, const HandState& state)>;
    void set_hand_state_callback(HandStateCallback cb);
    void on_modbus_read(uint8_t channel, uint16_t reg,  uint8_t device_id, const std::vector<int16_t>& values);

    void open_hand(int hand_side, uint16_t speed);
    void make_fist(int hand_side, uint16_t speed);
    void make_scissors(int hand_side, uint16_t speed);
    void make_ok(int hand_side, uint16_t speed);
    void wave_front(int hand_side, uint32_t speed);
    void wave_back(int hand_side, uint32_t speed);
    //人形机器人
    void welcome_pose();
    void control_hand_with_positions(int hand_side, const std::vector<uint16_t>& positions, uint32_t speed);

    // 打开手寄存器数据自动上报
    void enable_hand_state_reporting(uint8_t left_right, int on_off);
    void deal_upload_value(int side, const std::vector<int16_t>& raw_val);

    //void switch_servo_mode(int left_right, int on_off);

private:
    uint8_t hand_to_channel(int hand_side) const;
    uint8_t hand_to_device_id(int hand_side) const;

    mutable std::mutex state_mutex_;
    HandState left_state_;
    HandState right_state_;
    HandStateCallback state_callback_;
};

} // namespace unit
