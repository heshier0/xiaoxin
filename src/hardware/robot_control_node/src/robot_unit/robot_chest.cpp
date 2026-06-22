#include "robot_unit/robot_chest.hpp"
#include "modbus.h"
#include <cstdio>
#include <rclcpp/rclcpp.hpp>
#include <cmath>

namespace unit {

    static constexpr int32_t POS_TOLERANCE = 50;          // 允许误差范围

    static bool is_position_reached(int32_t current, int32_t target) {
        bool reached = std::abs(current - target) < POS_TOLERANCE;
        RCLCPP_DEBUG(rclcpp::get_logger("RobotChest"),
                     "is_position_reached: current=%d, target=%d, diff=%d, tolerance=%d, reached=%s",
                     current, target, std::abs(current - target), POS_TOLERANCE, reached ? "true" : "false");
        return reached;
    }

    RobotChest::RobotChest(std::shared_ptr<udp::UdpTransport> udp_transport)
        : IRobotUnit(udp_transport)
        , is_moving_(false)
        , current_target_(0) {

//        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "=== RobotChest Initialized ===");
//        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  DOOR_OPEN_POS = %d (0x%X)", DOOR_OPEN_POS, DOOR_OPEN_POS);
//        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  DOOR_CLOSE_POS = %d (0x%X)", DOOR_CLOSE_POS, DOOR_CLOSE_POS);
//        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  POS_TOLERANCE = %d", POS_TOLERANCE);
    }

    RobotChest::~RobotChest() {
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "RobotChest destructor called");
    }

    void RobotChest::open() {
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "========================================");
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "open() called");
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  is_moving = %d", is_moving_.load());
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  current_target = %d", current_target_.load());

        if (!udp_transport_->is_valid()) {
            RCLCPP_ERROR(rclcpp::get_logger("RobotChest"), "udp_transport is not valid when open AED door");
            return;
        }

        if (is_moving_.load()) {
            RCLCPP_WARN(rclcpp::get_logger("RobotChest"),
                        "Already moving (is_moving=true), cannot open now. Current target=%d",
                        current_target_.load());
            RCLCPP_WARN(rclcpp::get_logger("RobotChest"),
                        "You need to wait until current movement completes or reset.");
            return;
        }

        {
            std::lock_guard<std::mutex> lock(chest_state_mutex_);
            RCLCPP_INFO(rclcpp::get_logger("RobotChest"),
                        "Current position: %d (0x%X)", chest_state_.current_pos, chest_state_.current_pos);

            if (is_position_reached(chest_state_.current_pos, DOOR_OPEN_POS)) {
                RCLCPP_INFO(rclcpp::get_logger("RobotChest"),
                            "Door already open (pos=%d), skip opening.", chest_state_.current_pos);
                return;
            }
        }

        is_moving_.store(true);
        current_target_.store(DOOR_OPEN_POS);

        RCLCPP_INFO(rclcpp::get_logger("RobotChest"),
                    "Opening door... target=%d (0x%X)", DOOR_OPEN_POS, DOOR_OPEN_POS);
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "is_moving set to TRUE");
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "current_target set to %d", DOOR_OPEN_POS);

        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_stepper_target_pos(0x05, DOOR_OPEN_POS);
        udp::UdpTransport::pack_udp_frame(Chassis, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);

        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "UDP frame sent for opening");
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "========================================");
    }

    void RobotChest::close() {
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "========================================");
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "close() called");
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  is_moving = %d", is_moving_.load());
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  current_target = %d", current_target_.load());

        if (!udp_transport_->is_valid()) {
            RCLCPP_ERROR(rclcpp::get_logger("RobotChest"), "udp_transport is not valid when close AED door");
            return;
        }

        if (is_moving_.load()) {
            RCLCPP_WARN(rclcpp::get_logger("RobotChest"),
                        "Already moving (is_moving=true), cannot close now. Current target=%d",
                        current_target_.load());
            RCLCPP_WARN(rclcpp::get_logger("RobotChest"),
                        "You need to wait until current movement completes or reset.");
            return;
        }

        {
            std::lock_guard<std::mutex> lock(chest_state_mutex_);
            RCLCPP_INFO(rclcpp::get_logger("RobotChest"),
                        "Current position: %d (0x%X)", chest_state_.current_pos, chest_state_.current_pos);

            if (is_position_reached(chest_state_.current_pos, DOOR_CLOSE_POS)) {
                RCLCPP_INFO(rclcpp::get_logger("RobotChest"),
                            "Door already closed (pos=%d), skip closing.", chest_state_.current_pos);
                return;
            }
        }

        is_moving_.store(true);
        current_target_.store(DOOR_CLOSE_POS);

        RCLCPP_INFO(rclcpp::get_logger("RobotChest"),
                    "Closing door... target=%d (0x%X)", DOOR_CLOSE_POS, DOOR_CLOSE_POS);
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "is_moving set to TRUE");
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "current_target set to %d", DOOR_CLOSE_POS);

        udp::frame_t udp_frame;
        auto modbus_frame = ModbusBuilder::build_stepper_target_pos(0x05, DOOR_CLOSE_POS);
        udp::UdpTransport::pack_udp_frame(Chassis, modbus_frame.buf.get(), modbus_frame.len, udp_frame);
        udp_transport_->send_udp_frame(udp_frame, 1);

        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "UDP frame sent for closing");
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "========================================");
    }

    void RobotChest::deal_upload_value(const std::vector<int16_t>& data) {
  //      RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "========================================");
  //      RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "deal_upload_value() called");
    //    RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  data.size() = %zu", data.size());

        if (data.size() < 4) {
            RCLCPP_WARN(rclcpp::get_logger("RobotChest"),
                        "data size too small (%zu), need at least 4", data.size());
            RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "========================================");
            return;
        }

        // 打印原始数据
      //  RCLCPP_INFO(rclcpp::get_logger("RobotChest"),
     //               "Raw data: [%d, %d, %d, %d]",
       //             data[0], data[1], data[2], data[3]);

        std::lock_guard<std::mutex> lock(chest_state_mutex_);
        auto& state = chest_state_;

        int32_t old_pos = state.current_pos;
        int32_t new_pos = (static_cast<int32_t>(data[0]) << 16) | (static_cast<uint16_t>(data[1]) & 0xFFFF);
        state.current_pos = new_pos;
        state.updated_fields |= 0x01;

        state.total_travel = (static_cast<int32_t>(data[2]) << 16) | (static_cast<uint16_t>(data[3]) & 0xFFFF);
        state.updated_fields |= 0x02;

      //  RCLCPP_INFO(rclcpp::get_logger("RobotChest"),
      //              "Position updated: old=%d (0x%X), new=%d (0x%X), total_travel=%d, diff=%d",
      //              old_pos, old_pos, new_pos, new_pos, state.total_travel, std::abs(new_pos - old_pos));

        // 检查是否到达目标位置
        int32_t target = current_target_.load();
      //  RCLCPP_INFO(rclcpp::get_logger("RobotChest"),
      //              "Current target = %d (0x%X)", target, target);
      //  RCLCPP_INFO(rclcpp::get_logger("RobotChest"),
      //              "is_moving = %d", is_moving_.load());

        if (target != 0) {
            int32_t diff = std::abs(new_pos - target);
            bool reached = diff < POS_TOLERANCE;
            
        //    RCLCPP_INFO(rclcpp::get_logger("RobotChest"),
         //               "Target check: diff=%d, tolerance=%d, reached=%s",
          //              diff, POS_TOLERANCE, reached ? "YES" : "NO");
            
            if (reached) {
                bool was_moving = is_moving_.exchange(false);
               // RCLCPP_INFO(rclcpp::get_logger("RobotChest"), 
               //             "✓✓✓✓✓ REACHED TARGET POSITION! ✓✓✓✓✓");
               // RCLCPP_INFO(rclcpp::get_logger("RobotChest"),
               //             "  target=%d (0x%X), current=%d (0x%X)", target, target, new_pos, new_pos);
               // RCLCPP_INFO(rclcpp::get_logger("RobotChest"),
               //             "  was_moving=%d, setting is_moving to FALSE", was_moving);
                current_target_.store(0);
              //  RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  current_target reset to 0");
            } else {
                RCLCPP_INFO(rclcpp::get_logger("RobotChest"),
                            "Target not reached yet: remaining distance = %d", diff - POS_TOLERANCE);
            }
        } else {
          //  RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "No active target (target=0)");
            if (is_moving_.load()) {
            //    RCLCPP_WARN(rclcpp::get_logger("RobotChest"),
              //              "WARNING: is_moving=true but target=0! This is inconsistent!");
               // RCLCPP_WARN(rclcpp::get_logger("RobotChest"), "Auto-resetting is_moving to false");
                is_moving_.store(false);
            }
        }
        
      //  RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "After processing:");
      //  RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  is_moving = %d", is_moving_.load());
      //  RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  current_target = %d", current_target_.load());
      //  RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "========================================");
    }

    void RobotChest::printStatus() const {
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "=== RobotChest Status ===");
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  is_moving: %s", is_moving_.load() ? "true" : "false");
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  current_target: %d (0x%X)", 
                    current_target_.load(), current_target_.load());
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  current_position: %d (0x%X)", 
                    chest_state_.current_pos, chest_state_.current_pos);
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  total_travel: %d", chest_state_.total_travel);
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  DOOR_OPEN_POS: %d (0x%X)", DOOR_OPEN_POS, DOOR_OPEN_POS);
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  DOOR_CLOSE_POS: %d (0x%X)", DOOR_CLOSE_POS, DOOR_CLOSE_POS);
        RCLCPP_INFO(rclcpp::get_logger("RobotChest"), "  POS_TOLERANCE: %d", POS_TOLERANCE);
    }

} // namespace unit
