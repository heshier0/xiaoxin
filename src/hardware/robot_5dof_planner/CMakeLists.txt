cmake_minimum_required(VERSION 3.8)
project(robot_5dof_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(Eigen3 REQUIRED)

# 1. 告诉编译器从哪个源文件生成可执行程序，节点名为 task_planner_node
add_executable(robot_5dof_planner_node src/robot_5dof_planner_node.cpp)

target_include_directories(robot_5dof_planner_node PUBLIC
  ${EIGEN3_INCLUDE_DIRS}
)

# 2. 为这个节点添加对应的依赖库
ament_target_dependencies(robot_5dof_planner_node
  rclcpp
  geometry_msgs
  moveit_ros_planning_interface
)

# 3. 配置安装规则，把编译好的节点安装到系统的可执行路径中
install(TARGETS
  robot_5dof_planner_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
