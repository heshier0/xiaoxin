#pragma once

#include "robot_unit/common.hpp"

#include <cstdint>
#include <functional>
#include <limits>
#include <mutex>
#include <optional>
#include <unordered_map>

namespace unit {

class RobotHead : IRobotUnit {
public:
    using IRobotUnit::IRobotUnit;

    // struct StepperState {
    //     int32_t current_pos{0};
    //     int32_t total_travel{0};
    //     bool has_current{false};
    //     bool has_total{false};
    // };
    struct HeadState {
        int32_t h_current_pos{0};
        int32_t v_current_pos{0};
        int32_t h_total_travel{0};
        int32_t v_total_travel{0};
        uint8_t updated_fields{0};

        void reset() {
            // h_current_pos = 0;
            // v_current_pos = 0;
            // h_total_travel = 0;
            // v_total_travel = 0;
            updated_fields = 0;
        }

        bool completed() {
            if ((updated_fields & 0x0F) != 0x0F) {
                return false;
            }
            return true;
        }
    };

    using HeadStateCallback = std::function<void(const HeadState&)>;
    void set_head_state_callback(HeadStateCallback cb);

    void set_head_position(int direction, int pos);
    void apply_step_delta(int horiz_step, int vert_step);
    void update_head(int direction);

    // 打开底盘寄存器数据自动上报
    void enable_head_state_reporting(int on_off);

    void begin_head_position_query();
    void query_head_positions();
    void query_head_current_position(int direction);
    void query_head_max_position(int direction);
    void on_modbus_read(uint16_t reg, uint8_t dev_id, const std::vector<int16_t>& raw_val);

    void deal_upload_value(const std::vector<int16_t>& data);

    void reset();
    void turn_front();
    void node(int up_down);
    void shake(int left_right);

private:
    std::mutex state_mutex_;
    HeadStateCallback head_cb_;
    HeadState head_state_;
};

} // namespace unit
