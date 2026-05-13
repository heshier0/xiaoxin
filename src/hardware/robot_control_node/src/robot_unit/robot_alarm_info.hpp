#pragma once

#include "robot_unit/common.hpp"

#include <cstdint>
#include <functional>
#include <mutex>
#include <vector>
#include <array>

namespace unit {

class RobotAlarmInfo : IRobotUnit {
public:
    using IRobotUnit::IRobotUnit;

    struct AlarmState {
        int front_collision{ -1 };
        int back_collision{ -1 };
        int urgent_stop{ -1 };
        int charge_state{ -1 };
        // std::array<uint32_t, 5> ultrasonic{0, 0, 0, 0, 0};
        // bool ultrasonic_valid{false};
    };

    struct UltrasonicState {
        std::array<uint32_t, 5> ranges{0, 0, 0, 0, 0};
        bool valid{false};
    };

    struct BedWettingState 
    {
        bool bed_wetting_valid{false};
        std::vector<int16_t> web_wetting_vct;
    };

    using AlarmCallback = std::function<void(const AlarmState&)>;
    void set_alarm_callback(AlarmCallback cb);

    using UltrasonicCallback = std::function<void(const UltrasonicState&)>;
    void set_ultrasonic_callback(UltrasonicCallback cb);

    using BedWettingCallback = std::function<void(const BedWettingState&)>;
    void set_bed_wetting_callback(BedWettingCallback cb);

    using UrgentPressedCallback = std::function<void()>;
    void set_urgent_pressed_callback(UrgentPressedCallback cb);

    using UrgentReleasedCallback = std::function<void()>;
    void set_urgent_released_callback(UrgentReleasedCallback cb);
    
    void on_modbus_read(uint16_t reg, uint8_t dev_id, const std::vector<int16_t>& raw_val);
private:
    std::mutex cb_mutex_;
    AlarmCallback alarm_cb_;
    UltrasonicCallback ultrasonic_cb_;
    BedWettingCallback bed_wetting_cb_;
    AlarmState alarm_state_;
    UltrasonicState ultrasonic_state_;
    BedWettingState bed_wetting_state_;

    UrgentPressedCallback urgent_pressed_cb_;
    UrgentReleasedCallback urgent_released_cb_;



};

} // namespace unit
