#pragma once

#include "robot_unit/common.hpp"

#include <cstdint>
#include <functional>
#include <mutex>
#include <vector>

namespace unit {

class RobotBattery : IRobotUnit {
public:
    using IRobotUnit::IRobotUnit;

    struct BatteryState {
        float voltage = 0.0f;
        float current = 0.0f;
        float temperature = 0.0f;
        float SOC = 0.0f;
        float SOH = 0.0f;

        bool has_voltage = false;
        bool has_current = false;
        bool has_temperature = false;
        bool has_SOC = false;
        bool has_SOH = false;

        void reset();
        bool complete() const;
    };

    using BatteryCallback = std::function<void(const BatteryState&)>;
    void set_battery_callback(BatteryCallback cb);
    void begin_battery_query_round();
    void on_modbus_read(uint16_t reg, uint8_t dev_id, const std::vector<int16_t>& raw_val);

    void query_battery_all_states();
    void query_battery_voltage();
    void query_battery_current();
    void query_battery_temperature();
    void query_battery_SOC();
    void query_battery_SOH();

    void reset_system();
    void restart_mcu();

    void switch_ultrasonic(uint16_t enable);
    void deal_upload_value(const std::vector<int16_t>& raw_val);

private:
    mutable std::mutex battery_state_mutex_;
    BatteryState state_;
    BatteryCallback battery_callback_;
};

} // namespace unit
