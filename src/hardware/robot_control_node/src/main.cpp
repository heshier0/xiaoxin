
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>

#include <algorithm>
#include <thread>
#include "robot_node.hpp"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    
    // 设置信号处理，确保 Ctrl+C 能正确关闭
    rclcpp::install_signal_handlers();
    
    // On some macOS toolchains / CMake combinations, `std::make_shared<T>` (allocate_shared)
    //auto node = std::shared_ptr<RobotNode>(new RobotNode());
    auto node = std::make_shared<RobotNode>();
    auto logger = node->get_logger();
    
    const auto hardware_threads = std::thread::hardware_concurrency();
    const size_t executor_threads = std::max<size_t>(4, hardware_threads == 0 ? 4 : hardware_threads);
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), executor_threads);
    executor.add_node(node);

    RCLCPP_INFO(logger,
                "Robot Xiaoxin is running with MultiThreadedExecutor (%zu threads). Press Ctrl+C to exit.",
                executor_threads);

    executor.spin();

    RCLCPP_INFO(logger, "Received shutdown signal, cleaning up...");
    
    rclcpp::shutdown();

    RCLCPP_INFO(rclcpp::get_logger("main"), "All threads and resources cleaned up. Exiting.");
    
    return 0;
}   
