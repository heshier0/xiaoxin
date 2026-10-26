#include "mcu_upgrade.hpp"

#include <array>
#include <fstream>
#include <limits>
#include <stdexcept>

namespace mcu_upgrade {
namespace {

constexpr size_t kDeviceIdCount = 8;
constexpr size_t kHostLength = 32;
constexpr size_t kFileNameLength = 32;
constexpr size_t kRegisterDataLength = 98;

void append_u16(std::vector<uint8_t>& output, uint16_t value) {
    output.push_back(static_cast<uint8_t>(value >> 8));
    output.push_back(static_cast<uint8_t>(value & 0xff));
}

uint16_t modbus_crc16(const uint8_t* data, size_t length) {
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 1) ? static_cast<uint16_t>((crc >> 1) ^ 0xa001)
                            : static_cast<uint16_t>(crc >> 1);
        }
    }
    return crc;
}

void append_padded_string(
    std::vector<uint8_t>& output, const std::string& value, size_t field_length) {
    if (value.empty() || value.size() >= field_length) {
        throw std::invalid_argument("升级字符串为空或过长");
    }
    output.insert(output.end(), value.begin(), value.end());
    output.resize(output.size() + field_length - value.size(), 0);
}

}  // namespace

std::vector<Target> targets_for_file(const std::string& file_name) {
    if (file_name == "Y19_cp.bin") return {{19, 1, {1}}};
    if (file_name == "Y17_cp.bin") return {{17, 1, {101, 102}}, {17, 3, {201, 202}}};
    if (file_name == "Y18_cp.bin") return {{18, 1, {103, 104}}, {18, 3, {203, 204}}};
    if (file_name == "Y02_cp.bin") return {{2, 1, {2}}, {2, 3, {1}}};
    if (file_name == "Y15_cp.bin") return {{15, 2, {1, 2, 3}}};
    if (file_name == "Y25_cp.bin") return {{25, 2, {4, 5}}};
    return {};
}

uint16_t additive_checksum(const std::string& path, uint32_t& file_size) {
    std::ifstream stream(path, std::ios::binary);
    if (!stream) {
        throw std::runtime_error("无法打开升级包: " + path);
    }

    uint64_t size = 0;
    uint32_t sum = 0;
    std::array<char, 8192> buffer{};
    while (stream) {
        stream.read(buffer.data(), buffer.size());
        const auto count = stream.gcount();
        size += static_cast<uint64_t>(count);
        if (size > std::numeric_limits<uint32_t>::max()) {
            throw std::runtime_error("升级包超过 4 GiB");
        }
        for (std::streamsize i = 0; i < count; ++i) {
            sum += static_cast<uint8_t>(buffer[static_cast<size_t>(i)]);
        }
    }
    if (!stream.eof()) {
        throw std::runtime_error("读取升级包失败: " + path);
    }
    if (size == 0) {
        throw std::runtime_error("升级包为空: " + path);
    }
    file_size = static_cast<uint32_t>(size);
    return static_cast<uint16_t>(sum & 0xffff);
}

std::vector<uint8_t> build_upgrade_frame(
    const Target& target,
    uint16_t checksum,
    uint32_t file_size,
    const std::string& server_host,
    uint16_t server_port,
    const std::string& file_name) {
    if (target.device_ids.empty() || target.device_ids.size() > kDeviceIdCount) {
        throw std::invalid_argument("升级设备数量必须为 1 到 8");
    }

    std::vector<uint8_t> data;
    data.reserve(kRegisterDataLength);
    append_u16(data, 1);
    append_u16(data, 0);
    append_u16(data, target.device_type);
    append_u16(data, checksum);
    append_u16(data, static_cast<uint16_t>(file_size >> 16));
    append_u16(data, static_cast<uint16_t>(file_size & 0xffff));
    append_u16(data, target.port);
    append_u16(data, static_cast<uint16_t>(target.device_ids.size()));
    for (const auto id : target.device_ids) append_u16(data, id);
    for (size_t i = target.device_ids.size(); i < kDeviceIdCount; ++i) append_u16(data, 0);
    append_u16(data, server_port);
    append_padded_string(data, server_host, kHostLength);
    append_padded_string(data, file_name, kFileNameLength);

    std::vector<uint8_t> modbus{1, 0x10, 0x03, 0x00, 0x00, 0x30, 0x60};
    // MCU 现网协议样例的长度字段为 48 个寄存器，但实际带 49 个；必须保持该格式。
    modbus.insert(modbus.end(), data.begin(), data.end());
    const auto crc = modbus_crc16(modbus.data(), modbus.size());
    modbus.push_back(static_cast<uint8_t>(crc & 0xff));
    modbus.push_back(static_cast<uint8_t>(crc >> 8));

    std::vector<uint8_t> frame{0xfe, 0x00, 0x01};
    frame.insert(frame.end(), modbus.begin(), modbus.end());
    uint8_t outer_checksum = 0;
    for (const auto byte : frame) outer_checksum = static_cast<uint8_t>(outer_checksum + byte);
    frame.push_back(outer_checksum);
    return frame;
}

bool parse_progress(const std::vector<int16_t>& registers, Progress& progress) {
    if (registers.size() < 3) return false;
    progress.command = static_cast<uint16_t>(registers[0]);
    const auto packed_progress = static_cast<uint16_t>(registers[1]);
    progress.stage = static_cast<uint8_t>(packed_progress >> 8);
    progress.percent = static_cast<uint8_t>(packed_progress & 0xff);
    progress.device_type = static_cast<uint16_t>(registers[2]);
    return progress.command <= 1 && progress.stage <= 2 && progress.percent <= 100;
}

}  // namespace mcu_upgrade
