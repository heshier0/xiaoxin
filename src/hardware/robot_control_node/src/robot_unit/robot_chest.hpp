#pragma once

#include "robot_unit/common.hpp"

namespace unit {

class RobotChest : IRobotUnit {
public:
    using IRobotUnit::IRobotUnit;

    struct ChestState {
        int32_t current_pos{0};
        int32_t total_travel{0};
        uint8_t updated_fields{0};

        void reset() {
            current_pos = 0;
            total_travel = 0;
            updated_fields = 0;
        }

        bool completed() {
            if ((updated_fields & 0x03) != 0x03) {
                return false;
            }
            return true;
        }
    };

    void open();
    void close();

    void deal_upload_value(const std::vector<int16_t>& data);

private:
    std::mutex chest_state_mutex_;
    ChestState chest_state_;
    //ChestStateCallback chest_cb_;
};

} // namespace unit
