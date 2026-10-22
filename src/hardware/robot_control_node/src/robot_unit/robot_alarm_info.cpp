#include "robot_unit/robot_alarm_info.hpp"

namespace unit {

void RobotAlarmInfo::set_alarm_callback(AlarmCallback cb) {
    std::lock_guard<std::mutex> lock(cb_mutex_);
    alarm_cb_ = std::move(cb);
}

void RobotAlarmInfo::set_ultrasonic_callback(UltrasonicCallback cb) {
    std::lock_guard<std::mutex> lock(cb_mutex_);
    ultrasonic_cb_ = std::move(cb);
}

void RobotAlarmInfo::set_bed_wetting_callback(BedWettingCallback cb)
{
    std::lock_guard<std::mutex> lock(cb_mutex_);
    bed_wetting_cb_ = std::move(cb);
}

void RobotAlarmInfo::set_urgent_pressed_callback(UrgentPressedCallback cb) {
    std::lock_guard<std::mutex> lock(cb_mutex_);
    urgent_pressed_cb_ = std::move(cb);
}

void RobotAlarmInfo::set_urgent_released_callback(UrgentReleasedCallback cb) {
    std::lock_guard<std::mutex> lock(cb_mutex_);
    urgent_released_cb_ = std::move(cb);
}

// void RobotAlarmInfo::publish_snapshot() {
//         AlarmCallback cb;
//         {
//             std::lock_guard<std::mutex> lock(cb_mutex_);
//             cb = alarm_cb_;
//         }
//         if (cb) {
//             cb(alarm_state_);
//         }
//     }

void RobotAlarmInfo::on_modbus_read(uint16_t reg, uint8_t /*dev_id*/, const std::vector<int16_t>& raw_val) {
    if (raw_val.empty()) {
        std::perror("RobotAlarmInfo::on_modbus_read: raw_val is empty");
        return;
    }
    bool updated = false;
    bool ultrasonic_updated = false;
    bool bed_wetting_updated = false;

    // 寄存器分别上报，保留其它字段，防止充电或超声波消息清掉防撞、急停状态。

    ultrasonic_state_.valid = false;
    ultrasonic_state_.ranges.fill(0);

    bed_wetting_state_.bed_wetting_valid = false;
    bed_wetting_state_.web_wetting_vct.clear();

    int val = static_cast<int>(raw_val.at(0));
    // 无效寄存器值不能覆盖已经确认的停车状态。
    if ((reg == ALARM_STOP_FRONT_COLLISION || reg == ALARM_STOP_BACK_COLLISION ||
         reg == ALARM_STOP_URGENT || reg == ALARM_CHARGE_STATE) && val != 0 && val != 1) {
        return;
    }
    switch (reg) {
    case ALARM_STOP_FRONT_COLLISION:
        alarm_state_.front_collision = val;
        updated = true;
        break;
    case ALARM_STOP_BACK_COLLISION:
        alarm_state_.back_collision = val;
        updated = true;
        break;
    case ALARM_STOP_URGENT:
        alarm_state_.urgent_stop = val;
        if (val == 0 && urgent_pressed_cb_) {
            // 急停激活。
            urgent_pressed_cb_();
        } else if (val == 1 && urgent_released_cb_) {
            // 急停解除。
            urgent_released_cb_();
        }
        updated = true;
        break;
    case ALARM_CHARGE_STATE:
        alarm_state_.charge_state = val;
        updated = true;
        break;
    case US1_DATA:
        if (raw_val.size() >= 5) {
            for (size_t i = 0; i < 5; ++i) {
                ultrasonic_state_.ranges[i] = static_cast<uint16_t>(raw_val[i]);
            }
            ultrasonic_state_.valid = true;
            ultrasonic_updated = true;
        }
        break;
    case ALARM_BED_WETTING:
        {
            if (raw_val.size() == 7)
            {
                for (size_t i = 0; i < 7; i++)
                {
                    bed_wetting_state_.web_wetting_vct.push_back(raw_val[i]);
                }
                bed_wetting_state_.bed_wetting_valid = true;
                bed_wetting_updated = true;
            }
            break;
        }
    default:
        break;
    }
    if (updated) {
        // AlarmCallback cb;
        // {
        //     std::lock_guard<std::mutex> lock(cb_mutex_);
        //     cb = alarm_cb_;
        // }
        // if (cb) {
        //     cb(alarm_state_);
        // }
        if (alarm_cb_) {
            alarm_cb_(alarm_state_);
        }
    }
    if (ultrasonic_updated) {
        // UltrasonicCallback cb;
        // {
        //     std::lock_guard<std::mutex> lock(cb_mutex_);
        //     cb = ultrasonic_cb_;
        // }
        // if (cb) {
        //     cb(ultrasonic_state_);
        // }
        if (ultrasonic_cb_) {
            ultrasonic_cb_(ultrasonic_state_);
        }
    }
    if (bed_wetting_updated)
    {
        if (bed_wetting_cb_)
        {
            bed_wetting_cb_(bed_wetting_state_);
        }
    }
}

} // namespace unit
