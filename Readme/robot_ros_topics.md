# robot_xiaoxin ROS2 Topic 清单

更新于 2026-12-23。本文按工作区源码和配置整理，覆盖 `xiaoxin.service` 的主要话题和可选接口。第 11 节保留旧实机快照，仅供历史对照。表中的发布和订阅方向以所在小节的节点为准，创建端点不代表持续有数据。

## 默认启动与话题范围

- [打包启动脚本](../packaging/start_robot_service.sh) 默认使用 `ROS_DOMAIN_ID=31`，启动双相机、Yesense、雷达、双臂规划与底盘、轮速里程计和 EKF。打包版启动两个 rosbridge 实例（默认 9091、9092），[工作区脚本](../start_robot_service.sh) 只启动主端口。
- `open_server` 管理 AMCL 定位和 Nav2 核心（`launch_peripherals:=false`）。启动脚本另以 `launch_core:=false` 启动回充、ArUco 检测、速度仲裁和最终安全过滤。导航核心重启时，这些节点可继续在线。
- 正常定位链路为 `/map` + `/scan` → AMCL → `/amcl_pose` 和 `map→odom`。EKF 使用轮速前向速度和 IMU 偏航角速度，发布 `/odom` 和 `odom→base_link`。速度链路见第 6 节，回充例外见第 7 节。

## 如何实机验证

通过 `ssh user@192.168.42.1` 登录后，按实际部署目录和服务使用的域执行以下只读检查。

```bash
source /opt/ros/humble/setup.bash
source /opt/robot-xiaoxin/install/setup.bash  # Debian 包部署；旧工作区改用实际 install/setup.bash
export ROS_DOMAIN_ID=31  # 仓库脚本默认值；如有环境覆盖，以目标机 unit 为准
ros2 topic list -t --include-hidden-topics | sort
ros2 action list -t
```

查看单个 topic 的发布者与订阅者：

```bash
ros2 topic info /scan -v
ros2 topic info /navigation/scan_external -v
ros2 topic info /depth_obstacles/points -v
ros2 topic info /cmd_vel -v
ros2 topic echo /auto_dock/state --once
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
| `/tf` | `tf2_msgs/msg/TFMessage` | 动态 TF，含 `odom→base_link`（EKF）、`map→odom`（AMCL） |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | 静态 TF：`base_link→laser_link`、`base_link→gyro_link`、相机外参等 |

---

## 3. 传感器驱动

### 3.1 IMU（Yesense，`yesense_std_ros2`）

节点名：`yesense_pub`。导航主链路使用 `/imu/data_raw` → 滤波后 `/imu/data_nav`。

| Topic | 消息类型 | 方向 | 说明 |
|-------|----------|------|------|
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | 发布 | 原始 IMU，frame_id=`gyro_link`；零偏滤波与建图录制使用 |
| `/imu/data_nav` | `sensor_msgs/msg/Imu` | 发布 | `imu_gyro_bias_filter` 输出，EKF 使用其 angular_velocity.z |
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
| `/scan` | `sensor_msgs/msg/LaserScan` | 发布 | 2D 激光，frame_id=`laser_link`；AMCL、代价地图、控制器及安全过滤使用 |
| `/x10/lslidar_point_cloud` | `sensor_msgs/msg/PointCloud2` | 发布 | 原始点云（当前配置主要用 LaserScan） |
| `/x10/time_topic` | `std_msgs/msg/Float64` | 发布 | 雷达时间戳辅助 |
| `/x10/motor_control` | `std_msgs/msg/Int8` | 订阅 | 雷达电机控制 |

### 3.3 RealSense D435i（上下双相机，`realsense_bringup`）

`camera_name` 与 `camera_namespace` 分别为 `camera_upper` / `camera_lower`。下列为上相机典型 topic；下相机路径将 `camera_upper` 换为 `camera_lower` 即可。上相机开启深度对齐，关闭点云和 IMU；下相机关闭深度对齐，开启点云与 IMU，并接入深度避障过滤。

| Topic | 消息类型 | 说明 |
|-------|----------|------|
| `/camera_upper/camera_upper/color/image_raw` | `sensor_msgs/msg/Image` | RGB 图像 |
| `/camera_upper/camera_upper/color/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | task service 取图使用，依赖压缩传输插件 |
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

由 `realsense_bringup/launch/d435i.launch.py` 在下相机配置 `depth_obstacle_filter.enabled: true` 时启动。过滤器和 Nav2 的开关相互独立。三个候选点云名是过滤器的输入选择，实际发布者以驱动为准。

| 环境变量 | 生效配置与点云订阅 |
|---|---|
| `ROBOT_USE_DEPTH_OBSTACLES=false`（默认） | `nav2_params_origin.yaml`，两个代价地图和碰撞监控均不订阅深度点云。过滤器仍可输出点云和状态。 |
| `ROBOT_USE_DEPTH_OBSTACLES=true` | `nav2_params_depth_obstacles.yaml`，局部 `depth_voxel_layer`、全局 `depth_obstacle_layer` 和 `collision_monitor` 均使用点云，安全过滤器启用深度检查。 |

`ROBOT_REQUIRE_DEPTH_OBSTACLES` 默认关闭。单独设为 `true` 而未启用深度避障时，导航 launch 会报错。

| Topic | 消息类型 | 方向 | 说明 |
|-------|----------|------|------|
| `/depth_obstacles/points` | `sensor_msgs/msg/PointCloud2` | 发布 | 过滤后的前方障碍点云，frame=`base_link`；最大输出频率 8 Hz |
| `/depth_obstacle_filter/status` | `std_msgs/msg/String` | 发布 | 深度管线状态 JSON，配置 1 Hz，供 `robot_server` 和 `rotation_safety_filter` 判断健康状态 |

---

## 4. 底盘与本体状态（`robot_control_node`）

节点名：`robot_controller`。相对 topic 名解析为全局 `/topic`（无额外 namespace）。

### 4.1 订阅

| Topic | 消息类型 | 说明 |
|-------|----------|------|
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 最终下发到底盘的速度指令 |
| `/head_position` | `geometry_msgs/msg/Vector3` | 头部位置（x=水平, y=垂直） |
| `/upgrade_request` | `std_msgs/msg/String` | OTA 升级 JSON 命令 |
| `/mcu_restart` | `std_msgs/msg/String` | task service 发出的 MCU 重启命令 |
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
| `/shutdown_info`、`/boot_info` | `std_msgs/msg/String` | 关机和开机信息 |
| `/upgrade_status` | `std_msgs/msg/String` | MCU 升级状态 JSON；包含 `state`、`step`、当前设备、阶段和百分比 |

MCU 升级由 task service 的 `POST /stm32Upgrade` 触发。请求至少包含 `fileName`、`fileVer`；需要从平台下载时同时传 `fileUrl`，`requestId` 可由调用方指定，省略时由 task service 生成。task service 下载完成后在 `4333` 端口提供文件，通过常驻 ROS 节点发布 `/upgrade_request` 并订阅 `/upgrade_status`。`robot_control_node` 根据 `Y17_l_*`、`Y17_r_*` 等文件名前缀选择目标板卡并向 STM32 写入 `0x300` 开始的升级寄存器。

HTTP 调用方可通过 `GET /stm32Upgrade/status?requestId=<id>` 查询最新状态；同一时间只允许一个升级请求。也可直接观察 ROS 话题：

```bash
ros2 topic echo /upgrade_status --qos-durability transient_local
```

`state` 依次可能为 `COMMAND_SENT`、`COMMAND_ACKNOWLEDGED`、`HTTP_DOWNLOADING`、`YMODEM_TRANSFERRING`、`TRANSFER_COMPLETED` 或 `FAILED`。所有固件统一在 HTTP 达到 95% 时完成并释放升级占用；Y-Modem 不参与完成判定。默认 120 秒内未达到 95% 则失败。进度消息同时包含 `percent`、`httpPercent`、`deviceAddress`、`targetIds` 和 `completedIds`；`TRANSFER_COMPLETED` 不表示已验证设备重启后的版本。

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

### 5.1 轮速里程计与 EKF

| Topic | 消息类型 | 来源与用途 |
|---|---|---|
| `/wheel_odom` | `nav_msgs/msg/Odometry` | `wheel_odom_from_foot` 根据 `/foot_state` 计算，同时监听 `/cmd_vel`。轮速结果供 EKF、IMU 零偏滤波和业务层使用。 |
| `/wheel_odom/diagnostics` | `std_msgs/msg/String` | 轮速里程计诊断 |
| `/odom` | `nav_msgs/msg/Odometry` | EKF 的 `odometry/filtered` 重映射输出，配置 20 Hz，坐标系为 `odom`，子坐标系为 `base_link` |
| `/set_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | `robot_localization` 的滤波器位姿设置入口。地图重定位使用 `/initialpose`。 |

[ekf_odom.yaml](../src/navigation/slam_control/params/ekf_odom.yaml) 中 `odom0_config` 只启用 `/wheel_odom` 的前向线速度，`imu0_config` 只启用 `/imu/data_nav` 的 Z 轴角速度。EKF 同时发布 `odom→base_link`。

### 5.2 默认地图与定位（`amcl_localization.launch.py`）

| Topic | 消息类型 | 来源与用途 |
|---|---|---|
| `/map` | `nav_msgs/msg/OccupancyGrid` | `map_server` 发布静态栅格地图，AMCL、全局代价地图和 `robot_server` 使用 |
| `/scan` | `sensor_msgs/msg/LaserScan` | AMCL 的激光观测，结合 TF 中的里程计变换定位 |
| `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | `robot_server` 发布地图初始位姿，AMCL 订阅 |
| `/amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | AMCL 发布地图位姿和协方差，供 `robot_server` 判断定位状态 |
| `/particle_cloud` | `nav2_msgs/msg/ParticleCloud` | AMCL 粒子分布，供定位调试 |

`amcl_params.yaml` 设置 `tf_broadcast: true`，由 AMCL 发布 `map→odom`。Cartographer 的独立入口见第 9 节。

---

## 6. 导航栈（Nav2 + 安全链路）

[navigation.launch.py](../src/navigation/slam_control/launch/navigation.launch.py) 默认使用空命名空间。Nav2 核心组件加载到 `nav2_container`，碰撞监控和最终安全过滤分别作为独立节点运行。

### 6.1 速度指令链路

以下速度话题均为 `geometry_msgs/msg/Twist`。排查无运动时，可沿各级输入与输出检查指令在哪一步变为零。

```text
controller_server  → /cmd_vel_controller ─┐
behavior_server    → /cmd_vel_recovery   ─┼→ velocity_command_mux → /cmd_vel_nav
任务微调、脱困、自动回充 → /cmd_vel_alignment  ─┘
/cmd_vel_nav           → velocity_smoother       → /cmd_vel_pre_collision
/cmd_vel_pre_collision → collision_monitor       → /cmd_vel_collision
/cmd_vel_pre_collision + /cmd_vel_collision
                       → rotation_safety_filter  → /cmd_vel → robot_controller
```

`robot_server` 通过 `/navigation/velocity_owner` 指定允许的来源。`controller` 和 `recovery` 分别选择控制器和恢复指令，`alignment`、`escape`、`docking` 共用对齐输入。仲裁器按 20 Hz 输出，指令有效期为 0.5 秒，授权超过 0.6 秒未刷新时不放行。回充还检查 `/auto_dock/state` 的时效和阶段。

`ROBOT_DIRECT_CMD_TOPIC` 可覆盖对齐输入。配置为 `cmd_vel_nav` 或 `/cmd_vel_nav` 时会改回 `/cmd_vel_alignment`。任务层回充直发路径见第 7 节。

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

### 6.4 安全监控与数据健康

| Topic | 消息类型 | 来源与用途 |
|---|---|---|
| `/navigation/velocity_owner` | `std_msgs/msg/String` | `robot_server` → 仲裁器和安全过滤器 |
| `/navigation/scan_external` | `sensor_msgs/msg/LaserScan` | 安全过滤器从 `/scan` 剔除车体回波后发布，供碰撞监控使用 |
| `/navigation/collision_body_footprint` | `geometry_msgs/msg/PolygonStamped` | 安全过滤器发布车体轮廓，供碰撞监控的 `ApproachFootprint` 使用 |
| `/navigation/motion_safety` | `std_msgs/msg/String` | 安全过滤器向 `robot_server` 报告运动安全状态和拦截原因 |
| `/controller_server/navigation_data_health` | `std_msgs/msg/String` | 控制器数据健康状态 |
| `/local_costmap/navigation_data_health`、`/global_costmap/navigation_data_health` | `std_msgs/msg/String` | 两个代价地图的 `CostmapHealthLayer` 分别发布，业务层订阅 |

两套参数均配置 `StopFront`、`ApproachFootprint`、`SlowdownFront`，均关闭多边形可视化。深度模式额外接收第 3.4 节的点云。

### 6.5 Nav2 Action 状态

`robot_server` 订阅以下 `action_msgs/msg/GoalStatusArray` 话题。订阅端存在时，仍需用 `ros2 action list -t` 核对实际可用的 Action。

| 状态话题 | 当前启动配置 |
|---|---|
| `/navigate_to_pose/_action/status`、`/follow_path/_action/status` | 单点导航与路径跟踪 |
| `/spin/_action/status` | 旋转恢复。两套参数的行为插件均为 `spin`、`wait`。 |
| `/follow_waypoints/_action/status`、`/backup/_action/status`、`/drive_on_heading/_action/status` | 业务层保留监听，默认 launch 未加载航点跟随器，行为插件也未启用后退或沿航向行驶。 |

ROS 2 Action 的反馈和状态使用 `/_action/feedback`、`/_action/status` 话题。发送目标、取消和获取结果使用服务。

---

## 7. 回充与业务层

| Topic | 消息类型 | 来源与用途 |
|---|---|---|
| `/auto_dock/state` | `std_msgs/msg/String` | `auto_docking_node` 发布状态名字符串，业务层、ArUco 检测、仲裁器和安全过滤器订阅 |
| `/docking/marker_pose` | `geometry_msgs/msg/PoseStamped` | `aruco_detector` 输出 `base_link` 下的标记位姿，回充节点订阅 |
| `/docking/aruco_reprojection_error` | `std_msgs/msg/Float32` | ArUco 重投影误差 |
| `/docking/perception_status` | `std_msgs/msg/String` | 检测器感知状态 |
| `/charging_contact` | `std_msgs/msg/Bool` | 可选接触输入，当前底盘节点未提供该发布端 |
| `/battery_state`、`/alarm_state` | `sensor_msgs/msg/BatteryState`、`std_msgs/msg/String` | 回充节点读取电池充电状态和告警中的 `charge_state.value`（0 表示充电） |
| `/auto_dock/request` | `std_msgs/msg/Bool` | 低电量请求输出，`auto_start_on_low_battery` 默认关闭 |
| `/docking_collision_bypass` | `std_msgs/msg/Bool` | 任务层向安全过滤器发送回充旁路标志，过滤器还检查回充状态和指令 |
| `/task_goal` | `geometry_msgs/msg/PoseStamped` | `robot_server` 发布任务目标，供可视化使用 |
| `/client_count` | `std_msgs/msg/Int32` | rosbridge 客户端数量 |
| `/connected_clients` | `rosbridge_msgs/msg/ConnectedClients` | rosbridge 客户端列表 |

默认仅在 `SEARCH_ARUCO`、`VISUAL_APPROACH` 阶段订阅下相机的 `color/image_raw` 和 `color/camera_info`。回充节点在活动和离桩阶段订阅 `/odom`。`/auto_dock/start`、`/auto_dock/cancel`、`/auto_dock/leave` 是 `std_srvs/srv/Trigger` 服务。

**排查回充速度时要区分两个发布端。** `auto_docking_node` 默认发布到 `/cmd_vel_alignment`。任务层启用回充旁路时，`NavigationTaskManager._publish_direct_cmd` 改用 `ROBOT_DOCK_DIRECT_CMD_TOPIC`（默认 `/cmd_vel`），这部分指令不经过第 6.1 节的仲裁、平滑和安全过滤。

---

## 8. 机械臂 / MoveIt（`robot_5dof_planner.launch.py`）

与导航并行启动，用于 5 自由度双臂规划。

| Topic | 消息类型 | 方向 | 说明 |
|-------|----------|------|------|
| `/robot_5dof/left_arm/target_pose` | `geometry_msgs/msg/Pose` | 订阅 | 左臂目标位姿 |
| `/robot_5dof/right_arm/target_pose` | `geometry_msgs/msg/Pose` | 订阅 | 右臂目标位姿 |
| `/robot_controller/planner_target_joints` | `sensor_msgs/msg/JointState` | 发布 | 规划结果关节角 |
| `/joint_states` | `sensor_msgs/msg/JointState` | 订阅 | `robot_controller` 发布，`robot_state_publisher` 和 MoveIt 消费 |
| `/display_planned_path` | `moveit_msgs/msg/DisplayTrajectory` | 发布 | MoveIt 规划轨迹可视化 |
| `/monitored_planning_scene` | `moveit_msgs/msg/PlanningScene` | 发布 | 规划场景 |
| `/planning_scene` | `moveit_msgs/msg/PlanningScene` | 订阅 | 场景更新 |
| `/trajectory_execution_event` | `std_msgs/msg/String` | 订阅 | 轨迹执行事件 |

MoveIt `move_group` 还提供若干 **Action**（如 `/move_action`）与碰撞物体 topic；日常导航不依赖，实机可用 `ros2 action list -t` 查看完整列表。

---

## 9. 建图、独立定位与调试

### 9.1 Cartographer（`localization.launch.py`）

独立启动此定位入口时，使用 `/scan`、`/imu/data_nav` 和 `/odom`，由 Cartographer 提供 `map→odom`。以下话题不作为默认 AMCL 的上线判据。

| Topic | 消息类型 | 说明 |
|---|---|---|
| `/submap_list` | `cartographer_ros_msgs/msg/SubmapList` | 子图列表 |
| `/scan_matched_points2` | `sensor_msgs/msg/PointCloud2` | 匹配点云 |
| `/trajectory_node_list`、`/landmark_poses_list`、`/constraint_list` | `visualization_msgs/msg/MarkerArray` | 轨迹、路标和约束 |
| `/cartographer_pose`、`/cartographer/local_slam_pose`、`/cartographer/map_to_published_pose` | `nav_msgs/msg/Odometry` | 地图位姿、局部 SLAM 位姿和地图到发布坐标系的变换 |
| `/localization_drift_diagnostics`、`/localization_drift_event` | `std_msgs/msg/String` | `localization_drift_monitor` 的诊断和事件，受 `launch_drift_monitor` 控制 |

### 9.2 录制与仿真

[导航录制器](../src/navigation/robot_server/robot_server/bag_recorder.py) 默认关闭（`ROBOT_NAV_BAG_ENABLED=false`）。启用后，导航录制列表包含各级速度、定位、回充和安全状态，也列入 `/diagnostics` 和 `/bypass_events`。录制列表只指定要监听的话题，不能据此判断发布端是否存在。`ROBOT_RECORD_RAW_DEPTH_POINTS=true` 可追加下相机的三个候选点云话题。建图请求指定的录制范围如下。

| Topic | 消息类型 | 场景 | 说明 |
|---|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | mapping bag | 与定位相同 |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | mapping bag | 建图录制 |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | mapping bag | 静态外参 |
| `/odom` | `nav_msgs/msg/Odometry` | sim | `fake_localizition_node`（`navigation.launch.py sim:=true`） |

诊断脚本 `stamp_health_diag`（手动运行）订阅：`/scan`、`/imu/data_raw`、`/odom`、`/tf`。

---

## 10. 按现象排查

| 现象 | 建议按顺序检查 |
|---|---|
| 有轮速但定位不更新 | `/wheel_odom`、`/imu/data_nav` → `/odom` 和 `odom→base_link` → `/scan`、`/map`、`/amcl_pose` 和 `map→odom` |
| 有规划路径但底盘不动 | `/navigation/velocity_owner` → 第 6.1 节各级速度 → `/navigation/motion_safety` → `/foot_state` 和 `/wheel_odom` |
| 深度点云可见但未参与避障 | 检查深度开关和 `/depth_obstacle_filter/status`，再用 `ros2 topic info /depth_obstacles/points -v` 确认实际订阅者 |
| 回充没有标记位姿 | `/auto_dock/state` → 下相机彩色图和内参 → `/docking/perception_status` → `/docking/marker_pose` |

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

## 源码与配置索引

- 定位与里程计见 [AMCL 启动](../src/navigation/slam_control/launch/amcl_localization.launch.py)、[AMCL 参数](../src/navigation/slam_control/params/amcl_params.yaml) 和 [轮速与 EKF 启动](../src/navigation/slam_control/launch/wheel_odometry_ekf.launch.py)。
- 导航见 [默认参数](../src/navigation/slam_control/params/nav2_params_origin.yaml)、[深度参数](../src/navigation/slam_control/params/nav2_params_depth_obstacles.yaml)、[速度仲裁](../src/navigation/slam_control/slam_control/velocity_command_mux.py) 和 [安全过滤](../src/navigation/slam_control/slam_control/rotation_safety_filter.py)。
- 感知与回充见 [相机配置](../src/drivers/realsense_bringup/config/camera_config.yaml)、[回充参数](../src/navigation/slam_control/config/docking.yaml)、[回充节点](../src/navigation/slam_control/slam_control/auto_docking_node.py) 和 [任务调度](../src/navigation/robot_server/robot_server/navigation_task_manager.py)。
- 业务与底盘见 [导航服务](../src/navigation/robot_server/robot_server/http_server.py)、[底盘节点](../src/hardware/robot_control_node/src/robot_node.cpp) 和 [MCU 升级判定](../src/hardware/robot_control_node/src/mcu_upgrade.cpp)。
