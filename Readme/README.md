# 小新机器人文档索引

本目录按仓库当前代码与配置整理。运行中的机器人可能仍使用旧版 `/home/user/start_robot_service.sh`；部署前先在目标机核对 `systemctl cat xiaoxin.service`、`ROS_DOMAIN_ID` 和站点环境文件，不能把仓库默认值当作实机状态。

## 当前主链路

| 项目 | 仓库当前默认值或入口 |
| --- | --- |
| ROS | ROS 2 Humble；`packaging/start_robot_service.sh` 默认 `ROS_DOMAIN_ID=31`，现场环境可覆盖 |
| 服务 | Debian 包使用 `packaging/xiaoxin.service`；旧式工作区安装使用 `src/navigation/robot_server/systemd/xiaoxin.service` |
| 地图与定位 | `robot_server open_server` 创建 `NavigationServerV2`；正常导航使用 `amcl_localization.launch.py`、`.yaml/.pgm` 地图和 AMCL；Cartographer 用于建图、地图更新及旧定位链路 |
| 里程计 | `/foot_state` → `/wheel_odom` → EKF `/odom`；`ekf_odom.yaml` 的 `imu0_config` 当前全为 `false` |
| 导航 | `navigation.launch.py` 选用 `nav2_params_origin.yaml`；`ROBOT_USE_DEPTH_OBSTACLES=true` 时选用 `nav2_params_depth_obstacles.yaml` |
| 深度门禁 | `ROBOT_REQUIRE_DEPTH_OBSTACLES=false`；设为 `true` 时还须启用 `ROBOT_USE_DEPTH_OBSTACLES` |
| 行为树 | 单点 `nav_v2_replan_wait.xml`，多点 `nav_v2_through_replan_wait.xml`，由 launch 注入安装路径 |
| 速度链 | `/cmd_vel_controller`、`/cmd_vel_recovery`、`/cmd_vel_alignment` → `velocity_command_mux` → `/cmd_vel_nav` → `velocity_smoother` → `/cmd_vel_pre_collision` → `collision_monitor` → `/cmd_vel_collision` → `rotation_safety_filter` → `/cmd_vel` |
| HTTP 与 rosbridge | 包装脚本默认 2333、9091、9092；可由 `ROBOT_HTTP_PORT`、`ROBOT_ROSBRIDGE_PORT` 和 `ROBOT_ROSBRIDGE_PORT_SECONDARY` 覆盖 |

站点路径、地图名、深度开关及 AMCL 时效阈值见 `src/navigation/slam_control/config/robot_site.env.sh`；Debian 安装和目录布局见 `packaging/README.md`。仓库没有包含机器人当前的 `/etc/robot-xiaoxin/default.env`，因此只能确认代码默认值，不能确认现场覆盖值。

## 按用途查阅

| 用途 | 文档 |
| --- | --- |
| 启动和服务排查 | [xiaoxin_service_startup.md](xiaoxin_service_startup.md) |
| 导航结构、参数和行为 | [nav.md](nav.md)、[navigation_architecture_analysis.md](navigation_architecture_analysis.md) |
| 建图及定位模式 | [slam.md](slam.md) |
| ROS 话题和接口 | [robot_ros_topics.md](robot_ros_topics.md)、[task_service_xiaoxin_cloud_status.md](task_service_xiaoxin_cloud_status.md) |
| MCU 远程升级 | [mcu_remote_upgrade.md](mcu_remote_upgrade.md) |
| 深度避障和现场测试 | [depth_obstacle_field_test.md](depth_obstacle_field_test.md)、[depth_obstacle_reaction_distances.md](depth_obstacle_reaction_distances.md) |
| 地图编辑器操作 | [map_edit_user_errors_guide.md](map_edit_user_errors_guide.md) |
| 标定与目标定位 | [imu_calibration.md](imu_calibration.md)、[odom_calibration.md](odom_calibration.md)、[upper_camera_object_location.md](upper_camera_object_location.md) |
| 设备与网络实测 | [AP_5G.md](AP_5G.md)、[本机客户端接入机器人5G热点实施记录.md](本机客户端接入机器人5G热点实施记录.md)、[mali_gpu_enable.md](mali_gpu_enable.md) |

带具体日期、IP、网卡、GPU 或标定数值的章节是当时设备的实测记录。换机器或部署版本后，先核对对应硬件和配置，再复用命令。
