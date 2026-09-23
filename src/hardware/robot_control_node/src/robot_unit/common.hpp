#pragma once

#include "udp_transport.hpp"
#include "modbus_reg.h"

#include <cstdint>
#include <cstdio>
#include <ctime>
#include <cstdarg>
#include <cstdlib>
#include <string>
#include <vector>
#include <iomanip>
#include <sstream>


namespace unit {

constexpr uint32_t ReductionRatio = 100;        //机械臂电机减速比
constexpr uint32_t MotorUnitsFactor = 32768;    //一弧度对应的位置值
constexpr int32_t MotorMaxPos = 134217728;  //最大位置绝对值 （-134217728 ~ 134217728）
constexpr int32_t MotorMinPos = -134217728;

constexpr int ARM_JOINTS_COUNT = 4;  //4
constexpr int HAND_JOINTS_COUNT = 9; //9

constexpr int LEFT_FOOT = 0x02;
constexpr int RIGHT_FOOT = 0x01;

constexpr int LEFT_ARM = 0x00;
constexpr int RIGHT_ARM = 0x01;

constexpr int LEFT_HAND = 0x00;
constexpr int RIGHT_HAND = 0x01;

constexpr int HEAD_LEFT = 0x00;
constexpr int HEAD_RIGHT = 0x01;

constexpr int HEAD_UP = 0x00;
constexpr int HEAD_DOWN = 0x01;

//device id
const uint8_t Left_Arm_Joints[ARM_JOINTS_COUNT] = {LEFT_ARM_JOINT1, LEFT_ARM_JOINT2, LEFT_ARM_JOINT3, LEFT_ARM_JOINT4};
const uint8_t Right_Arm_Joints[ARM_JOINTS_COUNT] = {RIGHT_ARM_JOINT1, RIGHT_ARM_JOINT2, RIGHT_ARM_JOINT3, RIGHT_ARM_JOINT4};

// const uint8_t Left_Hand_Joints[HAND_JOINTS_COUNT] = {LEFT_ARM_JOINT5};
// const uint8_t Right_Hand_Joints[HAND_JOINTS_COUNT] = {RIGHT_ARM_JOINT5};

//channel
enum {
    Normal = 0xFE,          //非直通消息，由STM32解析
    Left_arm = 0x01,           //左机械臂
    Chassis = 0x02,           //底盘 舵盘
    Uart3 = 0x03,
    Right_arm = 0x04,           //右机械臂
    Battery = 0x05,           //电池 超声波
    Uart6 = 0x06,
    CAN1 = 0x07,
    CAN2 = 0x08,
    Alarm = 0xFC,    //252
    Timer_Upload = 0xFD   //253   定时器上报数据
};

struct FootKinematicsConfig {
    float wheel_diameter_m  = 0.245f;   // 轮直径 单位：m
    float wheel_base_m      = 0.349f;   // 轮距 单位：m
    float gear_ratio        = 51.0f;    // 电机减速比
    float motor_rpm_limit   = 3000.0f;  // 电机最大转速 rpm

    float max_v = 0.2f;       // 最大线速度 
    float max_w = 0.2f;       // 最大角速度
    float max_a = 0.2f;       // 最大线加速度（用于起步/加速）
    float max_alpha = 0.2f;   // 最大角加速度（用于起步/加速）
    float max_decel = 0.5f;   // 最大线减速度（用于减速/停止，通常比加速度大）
    float max_alpha_decel = 0.5f;  // 最大角减速度（用于减速/停止）

    // 编码器参数（仅用于累计位置/诊断）。不同 MCU/驱动器可能对 position
    // register 使用不同计数单位，因此必须做成可配置参数，不能把 65536
    // 当作未经标定的硬件真值。默认值保持旧行为，现场可通过“车轮精确转一圈”
    // 实验标定 encoder_counts_per_motor_rev。
    double encoder_counts_per_motor_rev = 65536.0;
};

struct WheelRPM {
    int left_rpm = 0;
    int right_rpm = 0;
};

struct VW {
    float v_mps = 0.0f;     // 线速度 m/s
    float w_radps = 0.0f;   // 角速度 rad/s
};

static inline std::vector<std::string> run_cmd_lines(const std::string& cmd) {
    std::vector<std::string> lines;

    std::printf("%s\n", cmd.c_str());
    FILE* pipe = popen(cmd.c_str(), "r");
    if (!pipe) {
        return lines;
    }
    char buf[4096];
    while (fgets(buf, sizeof(buf), pipe) != nullptr) {
        std::printf("%s\n", buf);
        lines.emplace_back(buf);
    }
    pclose(pipe);
    return lines;
}

static inline std::string trim(const std::string& str) {
    size_t a = str.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return "";
    size_t b = str.find_last_not_of(" \t\r\n");
    return str.substr(a, b - a + 1);
}

static inline std::string int16_to_hex_string(int16_t value)
{
    std::stringstream ss;
    ss << std::hex << std::uppercase << std::setfill('0') << std::setw(4) << (value & 0xFFFF);
    std::string result = ss.str();
    return result;
}

static inline void printf_with_timestamp(const char* format, ...) {
    auto now = std::chrono::system_clock::now();
    auto in_time_t = std::chrono::system_clock::to_time_t(now);
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;

    std::tm buf{};
    localtime_r(&in_time_t, &buf);

    char ts[32];
    std::snprintf(ts, sizeof(ts), "%04d-%02d-%02d %02d:%02d:%02d.%03ld",
             buf.tm_year + 1900, buf.tm_mon + 1, buf.tm_mday,
             buf.tm_hour, buf.tm_min, buf.tm_sec, ms.count());
    std::fprintf(stdout, "[%s] ", ts);

    va_list args;
    va_start(args, format);
    std::vfprintf(stdout, format, args);
    va_end(args);
}

class IRobotUnit {
public:
    explicit IRobotUnit(std::shared_ptr<udp::IUdpTransport> udp_transport)
        : udp_transport_(std::move(udp_transport)) {}

    virtual ~IRobotUnit() = default;

protected:
    std::shared_ptr<udp::IUdpTransport> udp_transport_;
};

} // namespace unit
