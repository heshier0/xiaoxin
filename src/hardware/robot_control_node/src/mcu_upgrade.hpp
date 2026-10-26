#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace mcu_upgrade {

struct Target {
    uint16_t device_type;
    uint16_t port;
    std::vector<uint16_t> device_ids;
};

struct Progress {
    uint16_t command;
    uint8_t stage;
    uint8_t percent;
    uint16_t device_type;
};

std::vector<Target> targets_for_file(const std::string& file_name);

uint16_t additive_checksum(const std::string& path, uint32_t& file_size);

std::vector<uint8_t> build_upgrade_frame(
    const Target& target,
    uint16_t checksum,
    uint32_t file_size,
    const std::string& server_host,
    uint16_t server_port,
    const std::string& file_name);

bool parse_progress(const std::vector<int16_t>& registers, Progress& progress);

}  // namespace mcu_upgrade
