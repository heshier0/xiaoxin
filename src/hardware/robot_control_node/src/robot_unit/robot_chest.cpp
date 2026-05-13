#include "robot_unit/robot_chest.hpp"
#include "modbus.h"
#include <cstdio>

namespace unit {

void RobotChest::open() {
        if (!udp_transport_->is_valid()) {
            std::perror("udp_transport is not valid when open AED door");
            return;
        }

        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_stepper_target_pos(0x05, 0x1000);
        //print_hex(modbus_frame.buf.get(), modbus_frame.len);
        udp::UdpTransport::pack_udp_frame(Chassis, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
        //print_hex(udp_frame.buf.get(), udp_frame.len);
    }
    void RobotChest::close() {
        if (!udp_transport_->is_valid()) {
            std::perror("udp_transport is not valid when close AED door");
            return;
        }

        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_stepper_target_pos(0x05, 0x012000);
        //print_hex(modbus_frame.buf.get(), modbus_frame.len);
        udp::UdpTransport::pack_udp_frame(Chassis, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);
    }

void RobotChest::deal_upload_value(const std::vector<int16_t>& data) {
    if (data.size() < 8) {
        //std::printf("[RobotChest]:data size is not 8\n");
        return;
    }
    std::lock_guard<std::mutex> lock(chest_state_mutex_);
    auto& state = chest_state_;

    state.current_pos = (static_cast<int32_t>(data[0]) << 16) | (static_cast<uint16_t>(data[1]) & 0xFFFF);
    state.updated_fields |= 0x01;  // bit 4

    state.total_travel = (static_cast<int32_t>(data[2]) << 16) | (static_cast<uint16_t>(data[3]) & 0xFFFF);
    state.updated_fields |= 0x02;  // bit 5

    // 检查是否所有数据都已更新，如果是则触发回调
    // if (state.completed() && chest_cb_) {
    //     //std::printf("[RobotChest]:chest callback.\n");
    //     auto cb = chest_cb_;
    //     cb(state);
    // }
}


} // namespace unit
