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
    uint8_t status;
    uint8_t device_address;
    uint8_t stage;
    uint8_t percent;
    uint16_t device_type;
    uint16_t checksum;
    uint32_t file_size;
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

bool parse_progress_frame(const std::vector<uint8_t>& frame, Progress& progress);

bool is_upgrade_ack_frame(const std::vector<uint8_t>& frame);

bool http_download_complete(uint8_t percent);

}  // namespace mcu_upgrade
