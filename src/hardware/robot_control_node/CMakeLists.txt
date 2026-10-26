cmake_minimum_required(VERSION 3.8)
project(robot_control_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)


if(APPLE)
  # In some conda setups, CMake's legacy FindPythonInterp can't locate the interpreter.
  # ROS 2's rosidl_generator_py still depends on PYTHON_EXECUTABLE via python_cmake_module.
  if(DEFINED ENV{CONDA_PREFIX})
    set(Python3_ROOT_DIR "$ENV{CONDA_PREFIX}")
    set(Python3_EXECUTABLE "$ENV{CONDA_PREFIX}/bin/python3")
    # Newer CMake versions use FindPython (not FindPython3) in rosidl_generator_py.
    # Point it at the same conda interpreter to avoid picking up system Python.
    set(Python_ROOT_DIR "$ENV{CONDA_PREFIX}")
    set(Python_EXECUTABLE "$ENV{CONDA_PREFIX}/bin/python")

    # Ensure installed binaries can find ROS 2 dylibs in the conda env.
    set(CMAKE_INSTALL_RPATH "$ENV{CONDA_PREFIX}/lib")
    set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
  endif()
  find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
  set(PYTHON_EXECUTABLE "${Python3_EXECUTABLE}")

  # On macOS, linking a C++ executable against `*_rosidl_generator_py` can break at runtime
  # (it expects Python symbols in the global namespace). These targets are not needed for C++.
  foreach(_pkg IN ITEMS std_msgs geometry_msgs sensor_msgs action_msgs)
    if(DEFINED ${_pkg}_TARGETS)
      set(_targets "${${_pkg}_TARGETS}")
      list(FILTER _targets EXCLUDE REGEX "rosidl_generator_py")
      set(${_pkg}_TARGETS "${_targets}")
    endif()
  endforeach()
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/HandAction.action"
  "action/ArmAction.action"
  "msg/JointState.msg"
  "msg/ArmSideState.msg"
  "msg/FootSideState.msg"
  "msg/HandSideState.msg"
  "msg/HeadState.msg"
  DEPENDENCIES action_msgs std_msgs builtin_interfaces)
ament_export_dependencies(rclcpp std_msgs rosidl_default_runtime)

include_directories(
  src
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${CMAKE_CURRENT_SOURCE_DIR}/src/nlohmann
)

add_executable(robot_controller 
  src/main.cpp 
  src/modbus.cpp
  src/mcu_upgrade.cpp
  src/unix_socket_server.cpp
  src/robot_unit/robot_arm.cpp
  src/robot_unit/robot_hand.cpp
  src/robot_unit/robot_head.cpp
  src/robot_unit/robot_chest.cpp
  src/robot_unit/robot_foot.cpp
  src/robot_unit/robot_battery.cpp
  src/robot_unit/robot_alarm_info.cpp
  src/robot_unit/robot_basic_info.cpp
  src/hand_action/hand_action_server.cpp
  src/arm_action/arm_action_server.cpp
  src/moveit_follow_joint_server.cpp
  src/robot_node.cpp
  src/udp_transport.cpp
)
ament_target_dependencies(robot_controller 
  rclcpp 
  rclcpp_action 
  std_msgs 
  geometry_msgs 
  sensor_msgs 
  control_msgs
  trajectory_msgs
  action_msgs
  rosidl_default_runtime
)
target_link_libraries(robot_controller Eigen3::Eigen)

if(APPLE)
  target_link_libraries(robot_controller Python3::Python)
endif()

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(robot_controller ${cpp_typesupport_target})

if(APPLE)
  # Strip Python message generator libs from the final link line (C++ node doesn't need them).
  get_target_property(_robot_controller_libs robot_controller LINK_LIBRARIES)
  if(_robot_controller_libs)
    set(_filtered_libs "${_robot_controller_libs}")
    list(FILTER _filtered_libs EXCLUDE REGEX "rosidl_generator_py")
    set_property(TARGET robot_controller PROPERTY LINK_LIBRARIES "${_filtered_libs}")
  endif()
endif()

install(TARGETS
  robot_controller
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY action
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY src/
  DESTINATION include/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.h"
  PATTERN "*.hpp"
) 

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_robot_alarm_snapshot
    test/test_robot_alarm_snapshot.cpp
    src/robot_unit/robot_alarm_info.cpp)
  # 发布构建也必须执行断言，不能让报警回归测试变成空检查。
  target_compile_options(test_robot_alarm_snapshot PRIVATE -UNDEBUG)
  add_test(NAME robot_alarm_snapshot COMMAND test_robot_alarm_snapshot)
  add_executable(test_mcu_upgrade
    test/test_mcu_upgrade.cpp
    src/mcu_upgrade.cpp)
  target_compile_options(test_mcu_upgrade PRIVATE -UNDEBUG)
  add_test(NAME mcu_upgrade COMMAND test_mcu_upgrade)
endif()

ament_package()
