#pragma once

#include "robot_unit/common.hpp"

#include <string>

namespace unit {

class RobotBasicInfo {
public:
    RobotBasicInfo() = default;
    ~RobotBasicInfo() = default;

    static std::string query_serial();
    static std::string query_board_model();
    static std::string query_firmware_version();
    static std::string query_os_version();
    static std::string query_wifi();
    static int query_volume();
    static void set_volume(int volume);

private:
    int network_type_; // 0: none, 1: wifi, 2: ethernet 3: 5G
};

} // namespace unit
