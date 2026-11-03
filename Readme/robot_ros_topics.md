# robot_xiaoxin ROS2 Topic 清单

记录时间：2026-07-09

## 当前仓库主链路速查

仓库默认 `ROS_DOMAIN_ID=31`（`packaging/start_robot_service.sh`，可覆盖）；正常导航定位使用 AMCL 的 `/amcl_pose`、`/map` 和 `map→odom`。EKF 当前只融合轮速配置，`imu0_config` 全为 `false`。`ROBOT_USE_DEPTH_OBSTACLES=false` 时深度 filter 即使发布点云，Nav2 也不消费；开启深度模式后局部和全局 costmap 都接收 `/depth_obstacles/points`。

```text
/cmd_vel_controller、/cmd_vel_recovery、/cmd_vel_alignment
  → velocity_command_mux → /cmd_vel_nav
  → velocity_smoother → /cmd_vel_pre_collision
  → collision_monitor → /cmd_vel_collision
  → rotation_safety_filter → /cmd_vel
```

以下清单和 2026-07-09 的完整 topic 快照记录的是当时实机，不能当作当前默认运行时的完整清单。实时值请在目标机加载其 ROS 环境后执行 `ros2 topic list -t`。

## 2026-07-09 实机与旧链路记录

本文档汇总 **小新机器人 `xiaoxin.service` 正常运行栈** 中使用的 ROS2 topic 及其消息类型。内容来自仓库源码、launch 配置、[`xiaoxin_service_startup.md`](xiaoxin_service_startup.md) 中的启动顺序，以及 2026-07-09 在机器人 `192.168.88.75` 上的 `ros2 topic list -t` 实机核对。

## 如何实机验证

机器人在线且 `xiaoxin.service` 为 `active` 时，可在机器人上执行：

```bash
source /opt/ros/humble/setup.bash
source /opt/robot-xiaoxin/install/setup.bash  # Debian 包部署；旧工作区改用实际 install/setup.bash
export ROS_DOMAIN_ID=31  # 仓库脚本默认值；如有环境覆盖，以目标机 unit 为准
ros2 topic list -t | sort
```

查看单个 topic 的发布者与订阅者：

```bash
ros2 topic info /scan -v
```

---

## 1. 系统默认

| Topic | 消息类型 | 说明 |
|-------|----------|------|
| `/parameter_events` | `rcl_interfaces/msg/ParameterEvent` | ROS2 参数变更事件 |
| `/rosout` | `rcl_interfaces/msg/Log` | 各节点日志聚合；`robot_server` 也会订阅 |

---

## 2. 坐标变换 (TF)

| Topic | 消息类型 | 说明 |
|-------|----------|------|
| `/tf` | `tf2_msgs/msg/TFMessage` | 动态 TF，含 `odom→base_link`（EKF）、`map→odom`（Cartographer） |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | 静态 TF：`base_link→laser_link`、`base_link→gyro_link`、相机外参等 |

---

## 3. 传感器驱动

### 3.1 IMU（Yesense，`yesense_std_ros2`）

节点名：`yesense_pub`。导航主链路使用 `/imu/data_raw` → 滤波后 `/imu/data_nav`。

| Topic | 消息类型 | 方向 | 说明 |
|-------|----------|------|------|
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | 发布 | 原始 IMU，frame_id=`gyro_link`；EKF / 建图 bag 使用 |
| `/imu/data_nav` | `sensor_msgs/msg/Imu` | 发布 | `imu_gyro_bias_filter` 输出，导航与 Cartographer 使用 |
| `/imu_data` | `yesense_interface/msg/ImuData` | 发布 | Yesense 厂商扩展格式 |
| `/sensor_10axis` | `yesense_interface/msg/ImuDataTenAxis` | 发布 | 十轴传感器数据 |
| `/euler_only` | `yesense_interface/msg/EulerOnly` | 发布 | 欧拉角 |
| `/robot_lord` | `yesense_interface/msg/RobotLord` | 发布 | 厂商姿态数据 |
| `/att_min_vru` | `yesense_interface/msg/AttitudeMinVru` | 发布 | 姿态（VRU） |
| `/att_min_ahrs` | `yesense_interface/msg/AttitudeMinAhrs` | 发布 | 姿态（AHRS） |
| `/att_all` | `yesense_interface/msg/AttitudeAllData` | 发布 | 完整姿态 |
| `/pos_only` | `yesense_interface/msg/PosOnly` | 发布 | 位置 |
| `/nav_min` | `yesense_interface/msg/NavMin` | 发布 | 导航最小集 |
| `/nav_min_utc` | `yesense_interface/msg/NavMinUtc` | 发布 | 带 UTC 的导航数据 |
| `/nav_all` | `yesense_interface/msg/NavAll` | 发布 | 完整导航数据 |
| `/pose_geo` | `geometry_msgs/msg/PoseStamped` | 发布 | 几何位姿（调试） |
| `/marker` | `visualization_msgs/msg/Marker` | 发布 | RViz 标记（调试） |

### 3.2 激光雷达（Leishen X10 M10P，`lslidar_driver`）

节点命名空间：`x10`；`/x10/scan` 重映射为 `/scan`。

| Topic | 消息类型 | 方向 | 说明 |
|-------|----------|------|------|
| `/scan` | `sensor_msgs/msg/LaserScan` | 发布 | 2D 激光，frame_id=`laser_link`；Nav2 / Cartographer / 碰撞监控使用 |
| `/x10/lslidar_point_cloud` | `sensor_msgs/msg/PointCloud2` | 发布 | 原始点云（当前配置主要用 LaserScan） |
| `/x10/time_topic` | `std_msgs/msg/Float64` | 发布 | 雷达时间戳辅助 |
| `/x10/motor_control` | `std_msgs/msg/Int8` | 订阅 | 雷达电机控制 |

### 3.3 RealSense D435i（上下双相机，`realsense_bringup`）

`camera_name` 与 `camera_namespace` 分别为 `camera_upper` / `camera_lower`。下列为上相机典型 topic；下相机路径将 `camera_upper` 换为 `camera_lower` 即可。上相机开启深度对齐但不开点云/IMU；下相机开启点云与 IMU，并接入深度避障过滤。

| Topic | 消息类型 | 说明 |
|-------|----------|------|
| `/camera_upper/camera_upper/color/image_raw` | `sensor_msgs/msg/Image` | RGB 图像 |
| `/camera_upper/camera_upper/color/camera_info` | `sensor_msgs/msg/CameraInfo` | RGB 相机内参 |
| `/camera_upper/camera_upper/color/metadata` | `realsense2_camera_msgs/msg/Metadata` | RGB 元数据 |
| `/camera_upper/camera_upper/depth/image_rect_raw` | `sensor_msgs/msg/Image` | 深度图 |
| `/camera_upper/camera_upper/depth/camera_info` | `sensor_msgs/msg/CameraInfo` | 深度相机内参 |
| `/camera_upper/camera_upper/depth/metadata` | `realsense2_camera_msgs/msg/Metadata` | 深度元数据 |
| `/camera_upper/camera_upper/aligned_depth_to_color/image_raw` | `sensor_msgs/msg/Image` | 对齐到彩色的深度 |
| `/camera_upper/camera_upper/aligned_depth_to_color/camera_info` | `sensor_msgs/msg/CameraInfo` | 对齐深度内参 |
| `/camera_upper/camera_upper/extrinsics/depth_to_color` | `realsense2_camera_msgs/msg/Extrinsics` | 深度到彩色外参 |
| `/camera_lower/camera_lower/imu` | `sensor_msgs/msg/Imu` | 下相机内置 IMU（上相机未启用） |
| `/camera_lower/camera_lower/depth/color/points` | `sensor_msgs/msg/PointCloud2` | 下相机彩色纹理点云；深度避障输入候选 |
| `/camera_lower/camera_lower/depth/points` | `sensor_msgs/msg/PointCloud2` | 下相机深度点云；深度避障输入候选 |
| `/camera_lower/camera_lower/points` | `sensor_msgs/msg/PointCloud2` | RealSense 点云兼容路径；深度避障输入候选 |

### 3.4 深度避障过滤（`depth_obstacle_filter`）

由 `realsense_bringup/launch/d435i.launch.py` 在下相机配置 `depth_obstacle_filter.enabled: true` 时启动。默认作为 Nav2 局部代价地图的 `depth_voxel_layer` 输入；`ROBOT_USE_DEPTH_OBSTACLES=false` 时 Nav2 会回退到不使用深度点云的参数文件。

| Topic | 消息类型 | 方向 | 说明 |
|-------|----------|------|------|
| `/depth_obstacles/points` | `sensor_msgs/msg/PointCloud2` | 发布 | 过滤后的前方障碍点云，frame=`base_link`；Nav2 局部 voxel layer 订阅 |
| `/depth_obstacle_filter/status` | `std_msgs/msg/String` | 发布 | 深度管线状态 JSON；`robot_server` 订阅并用于导航前深度安全检查 |

---

## 4. 底盘与本体状态（`robot_control_node`）

节点名：`robot_controller`。相对 topic 名解析为全局 `/topic`（无额外 namespace）。

### 4.1 订阅

| Topic | 消息类型 | 说明 |
|-------|----------|------|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 最终下发到底盘的速度指令 |
| `/head_position` | `geometry_msgs/msg/Vector3` | 头部位置（x=水平, y=垂直） |
| `/upgrade_request` | `std_msgs/msg/String` | OTA 升级 JSON 命令 |
| `/aed_cmd` | `std_msgs/msg/String` | 胸部/AED 控制 JSON 命令 |
| `/robot_controller/planner_target_joints` | `sensor_msgs/msg/JointState` | MoveIt 规划目标关节（替代部分反馈） |

### 4.2 发布

| Topic | 消息类型 | 说明 |
|-------|----------|------|
| `/foot_state` | `robot_control_node/msg/FootSideState` | 左右轮编码器/底盘状态；轮速里程计输入 |
| `/real_vel` | `geometry_msgs/msg/Twist` | 实际运动速度 |
| `/battery_state` | `sensor_msgs/msg/BatteryState` | 电池状态 |
| `/alarm_state` | `std_msgs/msg/String` | 告警 JSON（含充电状态等）；`robot_server` / 回充节点订阅 |
| `/left_hand_state` | `robot_control_node/msg/HandSideState` | 左手状态 |
| `/right_hand_state` | `robot_control_node/msg/HandSideState` | 右手状态 |
| `/left_arm_state` | `robot_control_node/msg/ArmSideState` | 左臂状态 |
| `/right_arm_state` | `robot_control_node/msg/ArmSideState` | 右臂状态 |
| `/head_state` | `robot_control_node/msg/HeadState` | 头部状态 |
| `/ultrasonic_ranges` | `std_msgs/msg/Int16MultiArray` | 超声波测距 |
| `/joint_states` | `sensor_msgs/msg/JointState` | 全身关节状态 |
| `/bed_wetting_info` | `std_msgs/msg/String` | 护理相关传感器信息 |
| `/upgrade_status` | `std_msgs/msg/String` | MCU 升级状态 JSON；包含 `state`、`step`、当前设备、阶段和百分比 |

MCU 升级由 task service 的 `POST /stm32Upgrade` 触发。请求至少包含 `fileName`、`fileVer`；需要从平台下载时同时传 `fileUrl`，`requestId` 可由调用方指定，省略时由 task service 生成。task service 下载完成后在 `4333` 端口提供文件，通过常驻 ROS 节点发布 `/upgrade_request` 并订阅 `/upgrade_status`。`robot_control_node` 根据 `Y17_l_*`、`Y17_r_*` 等文件名前缀选择目标板卡并向 STM32 写入 `0x300` 开始的升级寄存器。

HTTP 调用方可通过 `GET /stm32Upgrade/status?requestId=<id>` 查询最新状态；同一时间只允许一个升级请求。也可直接观察 ROS 话题：

```bash
ros2 topic echo /upgrade_status --qos-durability transient_local
```

`state` 依次可能为 `COMMAND_SENT`、`COMMAND_ACKNOWLEDGED`、`HTTP_DOWNLOADING`、`YMODEM_TRANSFERRING`、`TRANSFER_COMPLETED` 或 `FAILED`。所有固件统一在 HTTP 达到 98% 时完成并释放升级占用；Y-Modem 不参与完成判定。默认 120 秒内未达到 98% 则失败。进度消息同时包含 `percent`、`httpPercent`、`deviceAddress`、`targetIds` 和 `completedIds`；`TRANSFER_COMPLETED` 不表示已验证设备重启后的版本。

### 4.3 手部动作（`hand_action_server`，同进程）

| Topic | 消息类型 | 方向 | 说明 |
|-------|----------|------|------|
| `/hand_action_cmd/goal` | `std_msgs/msg/String` | 订阅 | 手部动作 JSON 命令 |
| `/hand_action_cmd/feedback` | `std_msgs/msg/String` | 发布 | 执行过程反馈 |
| `/hand_action_cmd/result` | `std_msgs/msg/String` | 发布 | 执行结果 |
| `/left_hand/joint_states` | `sensor_msgs/msg/JointState` | 发布 | 左手关节 |
| `/right_hand/joint_states` | `sensor_msgs/msg/JointState` | 发布 | 右手关节 |

### 4.4 手臂动作（`arm_action_server`，同进程）

| Topic | 消息类型 | 方向 | 说明 |
|-------|----------|------|------|
| `/arm_action_cmd/goal` | `std_msgs/msg/String` | 订阅 | 手臂动作 JSON 命令 |
| `/arm_action_cmd/feedback` | `std_msgs/msg/String` | 发布 | 执行过程反馈 |
| `/arm_action_cmd/result` | `std_msgs/msg/String` | 发布 | 执行结果 |

---

## 5. 里程计与定位

### 5.1 轮速里程计 + EKF（`wheel_odometry_ekf.launch.py`）

| Topic | 消息类型 | 方向 | 说明 |
|-------|----------|------|------|
| `/wheel_odom` | `nav_msgs/msg/Odometry` | 发布 | 由 `/foot_state` 积分；frame=`odom` |
| `/odom` | `nav_msgs/msg/Odometry` | 发布 | `robot_localization` EKF 融合 `/wheel_odom` + `/imu/data_nav`；并发布 `odom→base_link` TF |

`wheel_odom_from_foot` 同时订阅 `/cmd_vel`（用于运动学辅助，非必需输入）。

### 5.2 Cartographer 定位（`localization.launch.py`，由 `open_server` 拉起）

| Topic | 消息类型 | 方向 | 说明 |
|-------|----------|------|------|
| `/scan` | `sensor_msgs/msg/LaserScan` | 订阅 | 激光匹配 |
| `/imu/data_nav` | `sensor_msgs/msg/Imu` | 订阅 | launch 中 `/imu` 重映射到此 |
| `/odom` | `nav_msgs/msg/Odometry` | 订阅 | 外部里程计约束 |
| `/submap_list` | `cartographer_ros_msgs/msg/SubmapList` | 发布 | 子图列表 |
| `/scan_matched_points2` | `sensor_msgs/msg/PointCloud2` | 发布 | 匹配点云（可视化） |
| `/trajectory_node_list` | `visualization_msgs/msg/MarkerArray` | 发布 | 轨迹节点 |
| `/landmark_poses_list` | `visualization_msgs/msg/MarkerArray` | 发布 | 路标 |
| `/constraint_list` | `visualization_msgs/msg/MarkerArray` | 发布 | 约束可视化 |
| `/cartographer_pose` | `nav_msgs/msg/Odometry` | 发布 | SLAM 位姿（map 系，非 `/odom` 输入） |

Cartographer 通过 `/tf` 发布 **`map→odom`**。

### 5.3 地图服务（`map_server`）

| Topic | 消息类型 | 方向 | 说明 |
|-------|----------|------|------|
| `/map` | `nav_msgs/msg/OccupancyGrid` | 发布 | 静态栅格地图；Nav2 costmap / `robot_server` / map_edit 使用 |
| `/map_updates` | `map_msgs/msg/OccupancyGridUpdate` | 发布 | 地图增量更新（若启用） |

### 5.4 初始位姿

| Topic | 消息类型 | 方向 | 说明 |
|-------|----------|------|------|
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 订阅/发布 | `robot_server` 发布重定位；Cartographer 订阅 |
| `/set_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 订阅 | Nav2 / AMCL 兼容重定位入口；当前实机可见 |

---

## 6. 导航栈（Nav2 + 安全链路）

启动文件：`slam_control/launch/navigation.launch.py`。Nav2 组件运行在 `nav2_container` 内，无顶层 namespace。

### 6.1 速度指令链路

```text
controller_server          → /cmd_vel_nav
velocity_smoother          → /cmd_vel_pre_collision
collision_monitor          → /cmd_vel_collision
rotation_safety_filter     → /cmd_vel
robot_controller (底盘)      ← /cmd_vel
```

| Topic | 消息类型 | 方向 | 说明 |
|-------|----------|------|------|
| `/cmd_vel_nav` | `geometry_msgs/msg/Twist` | 发布 | Nav2 控制器输出；`robot_server` 任务层直连发布（过门/微调） |
| `/cmd_vel_pre_collision` | `geometry_msgs/msg/Twist` | 发布 | 速度平滑后；`auto_docking_node` 回充时也发布到此 |
| `/cmd_vel_collision` | `geometry_msgs/msg/Twist` | 发布 | 碰撞监控输出 |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 发布/订阅 | 最终底盘速度；安全滤波输出 + 回充精调直连 |
| `/cmd_vel_teleop` | `geometry_msgs/msg/Twist` | 发布/订阅 | 遥控速度输入（实机可见） |
| `/preempt_teleop` | `std_msgs/msg/Empty` | 发布/订阅 | 遥控抢占信号（实机可见） |
| `/docking_collision_bypass` | `std_msgs/msg/Bool` | 发布/订阅 | 回充时绕过旋转安全过滤；`robot_server` 发布，`rotation_safety_filter` 订阅 |

### 6.2 规划与代价地图

| Topic | 消息类型 | 说明 |
|-------|----------|------|
| `/plan` | `nav_msgs/msg/Path` | 全局路径（`planner_server`） |
| `/unsmoothed_plan` | `nav_msgs/msg/Path` | 平滑前全局路径 |
| `/plan_smoothed` | `nav_msgs/msg/Path` | 平滑后路径 |
| `/goal_pose` | `geometry_msgs/msg/PoseStamped` | Nav2 目标位姿入口 |
| `/speed_limit` | `nav2_msgs/msg/SpeedLimit` | 速度限制输入 |
| `/local_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` | 局部代价地图 |
| `/local_costmap/costmap_updates` | `map_msgs/msg/OccupancyGridUpdate` | 局部地图增量 |
| `/local_costmap/costmap_raw` | `nav2_msgs/msg/Costmap` | 原始代价地图（恢复行为等） |
| `/local_costmap/clearing_endpoints` | `sensor_msgs/msg/PointCloud2` | 障碍层清除射线端点 |
| `/local_costmap/footprint` | `geometry_msgs/msg/Polygon` | 局部 footprint 原始多边形 |
| `/local_costmap/published_footprint` | `geometry_msgs/msg/PolygonStamped` | 局部 footprint |
| `/depth_obstacles/points` | `sensor_msgs/msg/PointCloud2` | 局部 `depth_voxel_layer` 输入（默认启用） |
| `/global_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` | 全局代价地图 |
| `/global_costmap/costmap_raw` | `nav2_msgs/msg/Costmap` | 全局原始代价地图 |
| `/global_costmap/costmap_updates` | `map_msgs/msg/OccupancyGridUpdate` | 全局地图增量 |
| `/global_costmap/footprint` | `geometry_msgs/msg/Polygon` | 全局 footprint 原始多边形 |
| `/global_costmap/published_footprint` | `geometry_msgs/msg/PolygonStamped` | 全局 footprint |

### 6.3 定制控制器调试（RPP 插件）

| Topic | 消息类型 | 说明 |
|-------|----------|------|
| `/received_global_plan` | `nav_msgs/msg/Path` | 控制器收到的全局路径 |
| `/lookahead_point` | `geometry_msgs/msg/PointStamped` | 纯追踪前视点 |
| `/lookahead_collision_arc` | `nav_msgs/msg/Path` | 前向碰撞预测弧 |
| `/rpp_debug_data` | `std_msgs/msg/Float64MultiArray` | RPP 内部调试量 |

### 6.4 碰撞监控可视化（配置中 `visualize: False`，默认不发布）

| Topic | 消息类型 | 说明 |
|-------|----------|------|
| `/collision_slowdown_polygon` | `geometry_msgs/msg/PolygonStamped` | 减速区多边形 |
| `/collision_stop_center_polygon` | `geometry_msgs/msg/PolygonStamped` | 正前方急停区 |
| `/collision_stop_near_polygon` | `geometry_msgs/msg/PolygonStamped` | 近场宽减速区 |

### 6.5 Nav2 Action 状态（`robot_server` 订阅）

| Topic | 消息类型 | 说明 |
|-------|----------|------|
| `/navigate_to_pose/_action/status` | `action_msgs/msg/GoalStatusArray` | 单点导航 |
| `/follow_path/_action/status` | `action_msgs/msg/GoalStatusArray` | 路径跟踪 |
| `/follow_waypoints/_action/status` | `action_msgs/msg/GoalStatusArray` | 航点跟随 |
| `/spin/_action/status` | `action_msgs/msg/GoalStatusArray` | 原地旋转恢复 |
| `/backup/_action/status` | `action_msgs/msg/GoalStatusArray` | 后退恢复 |
| `/drive_on_heading/_action/status` | `action_msgs/msg/GoalStatusArray` | 沿航向行驶 |

完整 Action 接口还包括同名前缀下的 `/goal`、`/_action/feedback`、`/_action/result` 等（Nav2 标准，未逐一列出）。

---

## 7. 回充与业务层（`robot_server` / `slam_control`）

| Topic | 消息类型 | 方向 | 节点 | 说明 |
|-------|----------|------|------|------|
| `/docking/status` | `std_msgs/msg/String` | 发布/订阅 | `auto_docking_node` / `robot_server` | 回充状态 JSON |
| `/task_goal` | `geometry_msgs/msg/PoseStamped` | 发布 | `robot_server` | 任务目标位姿（可视化/调试） |
| `/client_count` | `std_msgs/msg/Int32` | 发布 | rosbridge | 当前 WebSocket 客户端数量 |
| `/connected_clients` | `rosbridge_msgs/msg/ConnectedClients` | 发布 | rosbridge | rosbridge 客户端列表 |
| `/alarm_state` | `std_msgs/msg/String` | 订阅 | `robot_server`, `auto_docking_node` | 充电状态等 |
| `/map` | `nav_msgs/msg/OccupancyGrid` | 订阅 | `robot_server` | 可达性检测 |
| `/odom` | `nav_msgs/msg/Odometry` | 订阅 | `robot_server`, `auto_docking_node` | 运动状态 |
| `/wheel_odom` | `nav_msgs/msg/Odometry` | 订阅 | `robot_server` | 轮速里程计 |
| `/scan` | `sensor_msgs/msg/LaserScan` | 订阅 | `robot_server`, `rotation_safety_filter` | 脱困/旋转安全 |
| `/depth_obstacle_filter/status` | `std_msgs/msg/String` | 订阅 | `robot_server` | 深度避障管线健康状态 |
| `/rosout` | `rcl_interfaces/msg/Log` | 订阅 | `robot_server` | 日志穿透 |

`robot_server` 还通过 **rosbridge**（端口 9091/9092）将上述 topic 暴露给 PC 端 `map_edit` 等工具。

---

## 8. 机械臂 / MoveIt（`robot_5dof_planner.launch.py`）

与导航并行启动，用于 5 自由度双臂规划。

| Topic | 消息类型 | 方向 | 说明 |
|-------|----------|------|------|
| `/robot_5dof/left_arm/target_pose` | `geometry_msgs/msg/Pose` | 订阅 | 左臂目标位姿 |
| `/robot_5dof/right_arm/target_pose` | `geometry_msgs/msg/Pose` | 订阅 | 右臂目标位姿 |
| `/robot_controller/planner_target_joints` | `sensor_msgs/msg/JointState` | 发布 | 规划结果关节角 |
| `/joint_states` | `sensor_msgs/msg/JointState` | 发布 | `robot_state_publisher`（URDF）与 `robot_controller` 均可能发布 |
| `/display_planned_path` | `moveit_msgs/msg/DisplayTrajectory` | 发布 | MoveIt 规划轨迹可视化 |
| `/monitored_planning_scene` | `moveit_msgs/msg/PlanningScene` | 发布 | 规划场景 |
| `/planning_scene` | `moveit_msgs/msg/PlanningScene` | 订阅 | 场景更新 |
| `/trajectory_execution_event` | `std_msgs/msg/String` | 订阅 | 轨迹执行事件 |

MoveIt `move_group` 还提供若干 **Action**（如 `/move_action`）与碰撞物体 topic；日常导航不依赖，实机可用 `ros2 topic list | grep move` 查看完整列表。

---

## 9. 建图 / 调试（非默认定定位模式）

| Topic | 消息类型 | 场景 | 说明 |
|-------|----------|------|------|
| `/scan` | `sensor_msgs/msg/LaserScan` | mapping bag | 与定位相同 |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | mapping bag | 建图录制 |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | mapping bag | 静态外参 |
| `/odom` | `nav_msgs/msg/Odometry` | sim | `fake_localizition_node`（`navigation.launch.py sim:=true`） |

诊断脚本 `stamp_health_diag`（手动运行）订阅：`/scan`、`/imu/data_raw`、`/odom`、`/tf`。

---

## 10. 按子系统汇总（导航主链路）

| 阶段 | 关键 Topic | 消息类型 |
|------|------------|----------|
| 感知 | `/scan` | `sensor_msgs/msg/LaserScan` |
| 感知 | `/depth_obstacles/points` | `sensor_msgs/msg/PointCloud2` |
| 感知 | `/imu/data_raw` → `/imu/data_nav` | `sensor_msgs/msg/Imu` |
| 底盘 | `/foot_state` | `robot_control_node/msg/FootSideState` |
| 里程计 | `/wheel_odom` → `/odom` | `nav_msgs/msg/Odometry` |
| 定位 | `/tf` (`map→odom→base_link`) | `tf2_msgs/msg/TFMessage` |
| 地图 | `/map` | `nav_msgs/msg/OccupancyGrid` |
| 规划 | `/plan` | `nav_msgs/msg/Path` |
| 控制 | `/cmd_vel_nav` → … → `/cmd_vel` | `geometry_msgs/msg/Twist` |
| 回充 | `/docking/status` | `std_msgs/msg/String` |

---

## 11. 2026-07-09 实机完整 Topic 列表

机器人 `192.168.88.75`，`xiaoxin.service=active`，`ROS_DOMAIN_ID=39`。

```text
/aed_cmd [std_msgs/msg/String]
/alarm_state [std_msgs/msg/String]
/arm_action_cmd/feedback [std_msgs/msg/String]
/arm_action_cmd/goal [std_msgs/msg/String]
/arm_action_cmd/result [std_msgs/msg/String]
/att_all [yesense_interface/msg/AttitudeAllData]
/att_min_ahrs [yesense_interface/msg/AttitudeMinAhrs]
/att_min_vru [yesense_interface/msg/AttitudeMinVru]
/attached_collision_object [moveit_msgs/msg/AttachedCollisionObject]
/battery_state [sensor_msgs/msg/BatteryState]
/bed_wetting_info [std_msgs/msg/String]
/behavior_server/transition_event [lifecycle_msgs/msg/TransitionEvent]
/behavior_tree_log [nav2_msgs/msg/BehaviorTreeLog]
/bond [bond/msg/Status]
/bt_navigator/transition_event [lifecycle_msgs/msg/TransitionEvent]
/camera_lower/camera_lower/accel/imu_info [realsense2_camera_msgs/msg/IMUInfo]
/camera_lower/camera_lower/accel/metadata [realsense2_camera_msgs/msg/Metadata]
/camera_lower/camera_lower/accel/sample [sensor_msgs/msg/Imu]
/camera_lower/camera_lower/color/camera_info [sensor_msgs/msg/CameraInfo]
/camera_lower/camera_lower/color/image_raw [sensor_msgs/msg/Image]
/camera_lower/camera_lower/color/image_raw/compressed [sensor_msgs/msg/CompressedImage]
/camera_lower/camera_lower/color/image_raw/compressedDepth [sensor_msgs/msg/CompressedImage]
/camera_lower/camera_lower/color/image_raw/theora [theora_image_transport/msg/Packet]
/camera_lower/camera_lower/color/metadata [realsense2_camera_msgs/msg/Metadata]
/camera_lower/camera_lower/depth/camera_info [sensor_msgs/msg/CameraInfo]
/camera_lower/camera_lower/depth/color/points [sensor_msgs/msg/PointCloud2]
/camera_lower/camera_lower/depth/image_rect_raw [sensor_msgs/msg/Image]
/camera_lower/camera_lower/depth/image_rect_raw/compressed [sensor_msgs/msg/CompressedImage]
/camera_lower/camera_lower/depth/image_rect_raw/compressedDepth [sensor_msgs/msg/CompressedImage]
/camera_lower/camera_lower/depth/image_rect_raw/theora [theora_image_transport/msg/Packet]
/camera_lower/camera_lower/depth/metadata [realsense2_camera_msgs/msg/Metadata]
/camera_lower/camera_lower/depth/points [sensor_msgs/msg/PointCloud2]
/camera_lower/camera_lower/extrinsics/depth_to_accel [realsense2_camera_msgs/msg/Extrinsics]
/camera_lower/camera_lower/extrinsics/depth_to_color [realsense2_camera_msgs/msg/Extrinsics]
/camera_lower/camera_lower/extrinsics/depth_to_depth [realsense2_camera_msgs/msg/Extrinsics]
/camera_lower/camera_lower/extrinsics/depth_to_gyro [realsense2_camera_msgs/msg/Extrinsics]
/camera_lower/camera_lower/gyro/imu_info [realsense2_camera_msgs/msg/IMUInfo]
/camera_lower/camera_lower/gyro/metadata [realsense2_camera_msgs/msg/Metadata]
/camera_lower/camera_lower/gyro/sample [sensor_msgs/msg/Imu]
/camera_lower/camera_lower/imu [sensor_msgs/msg/Imu]
/camera_lower/camera_lower/points [sensor_msgs/msg/PointCloud2]
/camera_upper/camera_upper/aligned_depth_to_color/camera_info [sensor_msgs/msg/CameraInfo]
/camera_upper/camera_upper/aligned_depth_to_color/image_raw [sensor_msgs/msg/Image]
/camera_upper/camera_upper/aligned_depth_to_color/image_raw/compressed [sensor_msgs/msg/CompressedImage]
/camera_upper/camera_upper/aligned_depth_to_color/image_raw/compressedDepth [sensor_msgs/msg/CompressedImage]
/camera_upper/camera_upper/aligned_depth_to_color/image_raw/theora [theora_image_transport/msg/Packet]
/camera_upper/camera_upper/color/camera_info [sensor_msgs/msg/CameraInfo]
/camera_upper/camera_upper/color/image_raw [sensor_msgs/msg/Image]
/camera_upper/camera_upper/color/image_raw/compressed [sensor_msgs/msg/CompressedImage]
/camera_upper/camera_upper/color/image_raw/compressedDepth [sensor_msgs/msg/CompressedImage]
/camera_upper/camera_upper/color/image_raw/theora [theora_image_transport/msg/Packet]
/camera_upper/camera_upper/color/metadata [realsense2_camera_msgs/msg/Metadata]
/camera_upper/camera_upper/depth/camera_info [sensor_msgs/msg/CameraInfo]
/camera_upper/camera_upper/depth/image_rect_raw [sensor_msgs/msg/Image]
/camera_upper/camera_upper/depth/image_rect_raw/compressed [sensor_msgs/msg/CompressedImage]
/camera_upper/camera_upper/depth/image_rect_raw/compressedDepth [sensor_msgs/msg/CompressedImage]
/camera_upper/camera_upper/depth/image_rect_raw/theora [theora_image_transport/msg/Packet]
/camera_upper/camera_upper/depth/metadata [realsense2_camera_msgs/msg/Metadata]
/camera_upper/camera_upper/extrinsics/depth_to_color [realsense2_camera_msgs/msg/Extrinsics]
/camera_upper/camera_upper/extrinsics/depth_to_depth [realsense2_camera_msgs/msg/Extrinsics]
/cartographer_pose [nav_msgs/msg/Odometry]
/client_count [std_msgs/msg/Int32]
/cmd_vel [geometry_msgs/msg/Twist]
/cmd_vel_collision [geometry_msgs/msg/Twist]
/cmd_vel_nav [geometry_msgs/msg/Twist]
/cmd_vel_pre_collision [geometry_msgs/msg/Twist]
/cmd_vel_teleop [geometry_msgs/msg/Twist]
/collision_monitor/transition_event [lifecycle_msgs/msg/TransitionEvent]
/collision_object [moveit_msgs/msg/CollisionObject]
/connected_clients [rosbridge_msgs/msg/ConnectedClients]
/constraint_list [visualization_msgs/msg/MarkerArray]
/controller_server/transition_event [lifecycle_msgs/msg/TransitionEvent]
/depth_obstacle_filter/status [std_msgs/msg/String]
/depth_obstacles/points [sensor_msgs/msg/PointCloud2]
/diagnostics [diagnostic_msgs/msg/DiagnosticArray]
/display_contacts [visualization_msgs/msg/MarkerArray]
/display_planned_path [moveit_msgs/msg/DisplayTrajectory]
/docking/status [std_msgs/msg/String]
/docking_collision_bypass [std_msgs/msg/Bool]
/euler_only [yesense_interface/msg/EulerOnly]
/foot_state [robot_control_node/msg/FootSideState]
/global_costmap/costmap [nav_msgs/msg/OccupancyGrid]
/global_costmap/costmap_raw [nav2_msgs/msg/Costmap]
/global_costmap/costmap_updates [map_msgs/msg/OccupancyGridUpdate]
/global_costmap/footprint [geometry_msgs/msg/Polygon]
/global_costmap/global_costmap/transition_event [lifecycle_msgs/msg/TransitionEvent]
/global_costmap/published_footprint [geometry_msgs/msg/PolygonStamped]
/goal_pose [geometry_msgs/msg/PoseStamped]
/hand_action_cmd/feedback [std_msgs/msg/String]
/hand_action_cmd/goal [std_msgs/msg/String]
/hand_action_cmd/result [std_msgs/msg/String]
/head_position [geometry_msgs/msg/Vector3]
/head_state [robot_control_node/msg/HeadState]
/imu/data_nav [sensor_msgs/msg/Imu]
/imu/data_raw [sensor_msgs/msg/Imu]
/imu_data [yesense_interface/msg/ImuData]
/initialpose [geometry_msgs/msg/PoseWithCovarianceStamped]
/joint_states [sensor_msgs/msg/JointState]
/landmark_poses_list [visualization_msgs/msg/MarkerArray]
/left_arm_state [robot_control_node/msg/ArmSideState]
/left_hand_state [robot_control_node/msg/HandSideState]
/local_costmap/clearing_endpoints [sensor_msgs/msg/PointCloud2]
/local_costmap/costmap [nav_msgs/msg/OccupancyGrid]
/local_costmap/costmap_raw [nav2_msgs/msg/Costmap]
/local_costmap/costmap_updates [map_msgs/msg/OccupancyGridUpdate]
/local_costmap/footprint [geometry_msgs/msg/Polygon]
/local_costmap/local_costmap/transition_event [lifecycle_msgs/msg/TransitionEvent]
/local_costmap/published_footprint [geometry_msgs/msg/PolygonStamped]
/lookahead_collision_arc [nav_msgs/msg/Path]
/lookahead_point [geometry_msgs/msg/PointStamped]
/map [nav_msgs/msg/OccupancyGrid]
/map_server/transition_event [lifecycle_msgs/msg/TransitionEvent]
/marker [visualization_msgs/msg/Marker]
/monitored_planning_scene [moveit_msgs/msg/PlanningScene]
/motion_plan_request [moveit_msgs/msg/MotionPlanRequest]
/nav_all [yesense_interface/msg/NavAll]
/nav_min [yesense_interface/msg/NavMin]
/nav_min_utc [yesense_interface/msg/NavMinUtc]
/odom [nav_msgs/msg/Odometry]
/parameter_events [rcl_interfaces/msg/ParameterEvent]
/plan [nav_msgs/msg/Path]
/plan_smoothed [nav_msgs/msg/Path]
/planner_server/transition_event [lifecycle_msgs/msg/TransitionEvent]
/planning_scene [moveit_msgs/msg/PlanningScene]
/planning_scene_world [moveit_msgs/msg/PlanningSceneWorld]
/pos_only [yesense_interface/msg/PosOnly]
/pose_geo [geometry_msgs/msg/PoseStamped]
/preempt_teleop [std_msgs/msg/Empty]
/real_vel [geometry_msgs/msg/Twist]
/received_global_plan [nav_msgs/msg/Path]
/right_arm_state [robot_control_node/msg/ArmSideState]
/right_hand_state [robot_control_node/msg/HandSideState]
/robot_5dof/left_arm/target_pose [geometry_msgs/msg/Pose]
/robot_5dof/right_arm/target_pose [geometry_msgs/msg/Pose]
/robot_controller/planner_target_joints [sensor_msgs/msg/JointState]
/robot_description [std_msgs/msg/String]
/robot_description_semantic [std_msgs/msg/String]
/robot_lord [yesense_interface/msg/RobotLord]
/rosout [rcl_interfaces/msg/Log]
/rpp_debug_data [std_msgs/msg/Float64MultiArray]
/scan [sensor_msgs/msg/LaserScan]
/scan_matched_points2 [sensor_msgs/msg/PointCloud2]
/sensor_10axis [yesense_interface/msg/ImuDataTenAxis]
/set_pose [geometry_msgs/msg/PoseWithCovarianceStamped]
/smoother_server/transition_event [lifecycle_msgs/msg/TransitionEvent]
/speed_limit [nav2_msgs/msg/SpeedLimit]
/submap_list [cartographer_ros_msgs/msg/SubmapList]
/task_goal [geometry_msgs/msg/PoseStamped]
/tf [tf2_msgs/msg/TFMessage]
/tf_static [tf2_msgs/msg/TFMessage]
/trajectory_execution_event [std_msgs/msg/String]
/trajectory_node_list [visualization_msgs/msg/MarkerArray]
/ultrasonic_ranges [std_msgs/msg/Int16MultiArray]
/unsmoothed_plan [nav_msgs/msg/Path]
/upgrade_request [std_msgs/msg/String]
/velocity_smoother/transition_event [lifecycle_msgs/msg/TransitionEvent]
/waypoint_follower/transition_event [lifecycle_msgs/msg/TransitionEvent]
/wheel_odom [nav_msgs/msg/Odometry]
/x10/lslidar_point_cloud [sensor_msgs/msg/PointCloud2]
/x10/motor_control [std_msgs/msg/Int8]
/x10/time_topic [std_msgs/msg/Float64]
```

---

## 参考

| 资源 | 路径 |
|------|------|
| 启动顺序 | [`Readme/xiaoxin_service_startup.md`](xiaoxin_service_startup.md) |
| 导航 launch | `src/navigation/slam_control/launch/navigation.launch.py` |
| Nav2 参数 | `src/navigation/slam_control/params/nav2_params_depth_obstacles.yaml`、`src/navigation/slam_control/params/nav2_params_origin.yaml` |
| D435i / 深度避障 | `src/drivers/realsense_bringup/config/camera_config.yaml`、`src/drivers/realsense_bringup/src/depth_obstacle_filter.cpp` |
| 底盘节点 | `src/hardware/robot_control_node/src/robot_node.cpp` |
| Cartographer topic 常量 | `src/navigation/localization/cartographer_ros/.../node_constants.h` |
