#pragma once

#include "nlohmann/json.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <string>

enum class ArmCommandMode { WAVE, POSE, CANCEL };

struct ArmTopicCommand {
    ArmCommandMode mode{ArmCommandMode::CANCEL};
    int arm_side{0};
    std::array<int, 4> angles{};
    bool has_rotate_wrist{false};
    uint16_t rotate_wrist{0};
    uint8_t cycles{0};
    float period_sec{0.0f};
};

inline constexpr int ARM_ANGLE_LIMITS[2][4][2] = {
    {{-44, 134}, {0, 89}, {-89, 89}, {-89, 0}},
    {{-134, 44}, {-89, 0}, {-89, 89}, {0, 89}},
};
inline constexpr int ROTATE_WRIST_MIN_DEG = -180;
inline constexpr int ROTATE_WRIST_MAX_DEG = 180;
inline constexpr int ROTATE_WRIST_MIN_RAW = 500;
inline constexpr int ROTATE_WRIST_MAX_RAW = 3800;

inline bool validate_arm_angles(
    int arm_side, const std::array<int, 4>& angles, std::string& error) {
    if (arm_side < 0 || arm_side > 1) {
        error = "arm_side must be 0 or 1";
        return false;
    }
    for (size_t i = 0; i < angles.size(); ++i) {
        const int min = ARM_ANGLE_LIMITS[arm_side][i][0];
        const int max = ARM_ANGLE_LIMITS[arm_side][i][1];
        if (angles[i] < min || angles[i] > max) {
            error = "angle[" + std::to_string(i) + "] must be " +
                    std::to_string(min) + ".." + std::to_string(max);
            return false;
        }
    }
    return true;
}

inline bool validate_rotate_wrist_deg(int rotate_wrist_deg, std::string& error) {
    if (rotate_wrist_deg < ROTATE_WRIST_MIN_DEG || rotate_wrist_deg > ROTATE_WRIST_MAX_DEG) {
        error = "rotate_wrist must be " + std::to_string(ROTATE_WRIST_MIN_DEG) +
                ".." + std::to_string(ROTATE_WRIST_MAX_DEG) + " degrees";
        return false;
    }
    return true;
}

inline uint16_t rotate_wrist_deg_to_raw(int rotate_wrist_deg) {
    const double ratio = static_cast<double>(rotate_wrist_deg - ROTATE_WRIST_MIN_DEG) /
                         static_cast<double>(ROTATE_WRIST_MAX_DEG - ROTATE_WRIST_MIN_DEG);
    return static_cast<uint16_t>(std::lround(
        ROTATE_WRIST_MIN_RAW + ratio * (ROTATE_WRIST_MAX_RAW - ROTATE_WRIST_MIN_RAW)));
}

inline bool parse_arm_topic_command(
    const std::string& payload, ArmTopicCommand& command, std::string& error) {
    using nlohmann::json;
    try {
        const auto j = json::parse(payload);
        if (!j.contains("mode") || !j.at("mode").is_string()) {
            error = "missing string field: mode";
            return false;
        }
        if (!j.contains("arm_side") || !j.at("arm_side").is_number_integer()) {
            error = "missing integer field: arm_side";
            return false;
        }

        command = ArmTopicCommand{};
        command.arm_side = j.at("arm_side").get<int>();
        if (command.arm_side < 0 || command.arm_side > 1) {
            error = "arm_side must be 0 or 1";
            return false;
        }

        const auto mode = j.at("mode").get<std::string>();
        if (mode == "cancel") {
            command.mode = ArmCommandMode::CANCEL;
            return true;
        }

        if (mode == "pose") {
            command.mode = ArmCommandMode::POSE;
            if (!j.contains("angles") || !j.at("angles").is_array() ||
                (j.at("angles").size() != command.angles.size() &&
                 j.at("angles").size() != command.angles.size() + 1)) {
                error = "angles must be an array of 4 or 5 integers";
                return false;
            }
            for (size_t i = 0; i < command.angles.size(); ++i) {
                if (!j.at("angles")[i].is_number_integer()) {
                    error = "angles must be an array of 4 or 5 integers";
                    return false;
                }
                command.angles[i] = j.at("angles")[i].get<int>();
            }
            const bool wrist_in_angles = j.at("angles").size() == command.angles.size() + 1;
            const bool wrist_in_field = j.contains("rotate_wrist");
            if (wrist_in_angles && wrist_in_field) {
                error = "provide rotate_wrist either as angles[4] or as a field, not both";
                return false;
            }
            if (wrist_in_angles || wrist_in_field) {
                const auto& wrist_value = wrist_in_angles ? j.at("angles")[4] : j.at("rotate_wrist");
                if (!wrist_value.is_number_integer()) {
                    error = "rotate_wrist must be an integer";
                    return false;
                }
                const int rotate_wrist = wrist_value.get<int>();
                if (!validate_rotate_wrist_deg(rotate_wrist, error)) return false;
                command.has_rotate_wrist = true;
                command.rotate_wrist = rotate_wrist_deg_to_raw(rotate_wrist);
            }
            return validate_arm_angles(command.arm_side, command.angles, error);
        }

        if (mode != "wave") {
            error = "mode must be wave, pose, or cancel";
            return false;
        }
        command.mode = ArmCommandMode::WAVE;
        const char* fields[] = {
            "lift_angle", "extend_angle", "roll_angle", "elbow_angle"};
        for (size_t i = 0; i < command.angles.size(); ++i) {
            if (!j.contains(fields[i]) || !j.at(fields[i]).is_number_integer()) {
                error = std::string("missing integer field: ") + fields[i];
                return false;
            }
            command.angles[i] = j.at(fields[i]).get<int>();
        }
        if (!validate_arm_angles(command.arm_side, command.angles, error)) return false;
        if (j.contains("rotate_wrist")) {
            if (!j.at("rotate_wrist").is_number_integer()) {
                error = "rotate_wrist must be an integer";
                return false;
            }
            const int rotate_wrist = j.at("rotate_wrist").get<int>();
            if (!validate_rotate_wrist_deg(rotate_wrist, error)) return false;
            command.has_rotate_wrist = true;
            command.rotate_wrist = rotate_wrist_deg_to_raw(rotate_wrist);
        }
        if (!j.contains("cycles") || !j.at("cycles").is_number_integer()) {
            error = "missing integer field: cycles";
            return false;
        }
        const int cycles = j.at("cycles").get<int>();
        if (cycles < 1 || cycles > 255) {
            error = "cycles must be 1..255";
            return false;
        }
        command.cycles = static_cast<uint8_t>(cycles);
        if (!j.contains("period_sec") || !j.at("period_sec").is_number()) {
            error = "missing number field: period_sec";
            return false;
        }
        const double period = j.at("period_sec").get<double>();
        if (!std::isfinite(period) || period <= 0.0) {
            error = "period_sec must be positive";
            return false;
        }
        command.period_sec = static_cast<float>(period);
        return true;
    } catch (const std::exception& e) {
        error = std::string("invalid JSON: ") + e.what();
        return false;
    }
}
