#include "robot_unit/robot_alarm_info.hpp"

#include <cassert>

int main() {
    unit::RobotAlarmInfo alarm(nullptr);
    unit::RobotAlarmInfo::AlarmState snapshot;
    alarm.set_alarm_callback([&](const auto & state) { snapshot = state; });

    // 未注册硬件停控回调也应能解析急停，且其它寄存器不能解除它。
    alarm.on_modbus_read(ALARM_STOP_URGENT, 0, {0});
    alarm.on_modbus_read(ALARM_CHARGE_STATE, 0, {1});
    alarm.on_modbus_read(ALARM_STOP_URGENT, 0, {-1});
    alarm.on_modbus_read(ALARM_STOP_FRONT_COLLISION, 0, {0});
    alarm.on_modbus_read(US1_DATA, 0, {1000, 1000, 1000, 1000, 1000});
    alarm.on_modbus_read(ALARM_STOP_BACK_COLLISION, 0, {1});
    assert(snapshot.urgent_stop == 0);
    assert(snapshot.front_collision == 0);
    assert(snapshot.back_collision == 1);
    assert(snapshot.charge_state == 1);

    alarm.on_modbus_read(ALARM_STOP_URGENT, 0, {1});
    assert(snapshot.urgent_stop == 1);
    assert(snapshot.front_collision == 0);
    alarm.on_modbus_read(ALARM_STOP_FRONT_COLLISION, 0, {1});
    assert(snapshot.front_collision == 1);
}
