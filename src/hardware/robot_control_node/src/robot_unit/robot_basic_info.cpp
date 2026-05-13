#include "robot_unit/robot_basic_info.hpp"
#include <fstream>
#include <iterator>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include "nlohmann/json.hpp"

using json = nlohmann::json;

namespace unit {

std::string RobotBasicInfo::query_serial() {
        std::ifstream serial_file("/proc/cpuinfo");
        if (!serial_file.is_open()) {
            return {};
        }  
        
        std::string line;
        while (std::getline(serial_file, line)) {
            auto pos = line.find("Serial");
            if (pos != std::string::npos) {
                pos = line.find(":");
                if (pos != std::string::npos) {
                    std::string serial = line.substr(pos + 1);
                    // 去除前后空格
                    serial.erase(0, serial.find_first_not_of(" \t"));
                    serial.erase(serial.find_last_not_of(" \t") + 1);
                    return serial;
                }
            }
        }
        return {};
    }
    std::string RobotBasicInfo::query_board_model() {
        std::ifstream model_file("/proc/device-tree/model");
        if (!model_file.is_open()) {
            return {};
        }
        std::string model((std::istreambuf_iterator<char>(model_file)),
                           std::istreambuf_iterator<char>());
        while (!model.empty() && (model.back() == '\0' || model.back() == '\n' || model.back() == '\r')) {
            model.pop_back();
        }

        return model;
    }
    std::string RobotBasicInfo::query_firmware_version() {
        std::ifstream in("/etc/boardinfo/bom_version");
        if (!in.is_open()) {
            return {};
        }
        std::string version((std::istreambuf_iterator<char>(in)),
                           std::istreambuf_iterator<char>());
        while (!version.empty() && (version.back() == '\0' || version.back() == '\n' || version.back() == '\r')) {
            version.pop_back();
        }

        return version;
    }
    std::string RobotBasicInfo::query_os_version() {
        std::ifstream in("/etc/issue");
        if (!in.is_open()) {
            return {};
        }
        std::string version((std::istreambuf_iterator<char>(in)),
                           std::istreambuf_iterator<char>());
        while (!version.empty() && (version.back() == '\0' || version.back() == '\n' || version.back() == '\r')) {
            version.pop_back();
        }

        return version;
    }
    std::string RobotBasicInfo::query_wifi() {
        std::string cmd = "nmcli -t -f SSID,SIGNAL,SECURITY device wifi list";
        auto lines = run_cmd_lines(cmd);
        
        if (lines.empty()) {
            // nmcli命令执行失败或没有找到WiFi网络，返回空的JSON数组
            RCLCPP_WARN(rclcpp::get_logger("robot_unit"), "nmcli command failed or returned no results");
            return "[]";
        }   

        std::vector<json> networks;
        
        // 解析nmcli的输出格式：SSID:SIGNAL:SECURITY
        for (auto &raw : lines) {
            std::string line = trim(raw);
            
            if (line.empty()) {
                continue;
            }
            
            auto pos1 = line.find(":");
            if (pos1 != std::string::npos) {
                auto pos2 = line.find(":", pos1 + 1);
                json j;
                
                if (pos2 != std::string::npos) {
                    // 标准格式：有三个字段
                    j["SSID"] = line.substr(0, pos1);
                    j["SIGNAL"] = line.substr(pos1 + 1, pos2 - pos1 - 1);
                    j["SECURITY"] = line.substr(pos2 + 1);
                } else {
                    // 可能只有两个字段
                    j["SSID"] = line.substr(0, pos1);
                    j["SIGNAL"] = line.substr(pos1 + 1);
                    j["SECURITY"] = "";
                }
                
                // 尝试将信号强度转换为整数
                try {
                    j["SIGNAL"] = std::stoi(j["SIGNAL"].get<std::string>());
                } catch (...) {
                    // 如果转换失败，保持原样
                }
                
                networks.push_back(j);
            } else {
                // 如果不是标准格式，跳过这一行
                continue;
            }
        }
        
        json out = networks;
        std::string result = out.dump();
        return result;
    }
    int RobotBasicInfo::query_volume() {
        std::string cmd = "amixer sget PCM";
        auto lines = run_cmd_lines(cmd);
        if (lines.empty()) {
            RCLCPP_WARN(rclcpp::get_logger("robot_unit"), "Failed to get volume");
            return -1;
        }
        
        for (auto& line : lines) {
           std::size_t pos_percent = line.find('%');
           if (pos_percent == std::string::npos) {
                continue;
            }
            std::size_t pos_lbracket = line.rfind('[', pos_percent);
            if (pos_lbracket == std::string::npos) {
                continue;
            }

            std::string vol_str = line.substr(pos_lbracket + 1, pos_percent - pos_lbracket - 1);
            trim(vol_str);
            if (vol_str.empty()) {
                continue;
            }

            try {
                int volume = std::stoi(vol_str);
                if (volume < 50) { volume = 50; }   
                if (volume > 100) { volume = 100; }
                return (volume - 50) * 2; // 转换为0-100范围
            } catch (...) {
                continue;
            }
        }

        return -1;
    }
    void RobotBasicInfo::set_volume(int volume) {
        if (volume < 0 && volume > 100) {
            RCLCPP_WARN(rclcpp::get_logger("robot_unit"), "Volume out of range: %d", volume);
            return;
        }   
        int value = volume / 2 + 50; // 转换为50-100范围

        std::string cmd = "amixer sset PCM " + std::to_string(value) + "%";
	run_cmd_lines(cmd);

        return;
    }

} // namespace unit
