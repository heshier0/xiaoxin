#pragma once

#include "robot_unit/common.hpp"
#include <mutex>
#include <atomic>
#include <chrono>
#include <vector>

namespace unit {

class RobotChest : public IRobotUnit {
public:
    explicit RobotChest(std::shared_ptr<udp::UdpTransport> udp_transport);
    ~RobotChest();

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
            return (updated_fields & 0x03) == 0x03;
        }
    };

    void open();
    void close();
    void deal_upload_value(const std::vector<int16_t>& data);
    void printStatus() const;

private:
    static constexpr int32_t DOOR_OPEN_POS = 0x1000;      // 开门目标位置 (4096)
    static constexpr int32_t DOOR_CLOSE_POS = 0x012000;   // 关门目标位置 (73728)
    
    std::mutex chest_state_mutex_;
    ChestState chest_state_;
    
    std::atomic<bool> is_moving_{false};
    std::atomic<int32_t> current_target_{0};
};

} // namespace unit
