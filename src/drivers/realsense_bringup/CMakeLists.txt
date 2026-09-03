cmake_minimum_required(VERSION 3.8)
project(realsense_bringup)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(depth_obstacle_filter src/depth_obstacle_filter.cpp)
ament_target_dependencies(depth_obstacle_filter
  rclcpp
  sensor_msgs
  std_msgs
  std_srvs
  tf2
  tf2_ros
)

install(TARGETS depth_obstacle_filter
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
