# 小新机器人导航架构分析

以仓库当前入口为准：`robot_server open_server` 使用 `NavigationServerV2`，正常导航定位使用 AMCL，地图编辑中的建图与更新继续使用 Cartographer。现场 unit 及环境覆盖需单独核对。

## 依赖关系

```mermaid
flowchart TB
  Foot["/foot_state"] --> Wheel["wheel_odom_from_foot"] --> EKF["EKF /odom"]
  IMU["/imu/data_raw"] --> Filter["/imu/data_nav"]
  Scan["/scan"] --> AMCL["AMCL map→odom"]
  Map["map_server /map"] --> AMCL
  EKF --> AMCL
  AMCL --> Health["定位健康检查"] --> API["robot_server HTTP"]
  Map --> Nav["Nav2"]
  Scan --> Nav
  EKF --> Nav
  API --> Nav
  Nav --> Mux["速度复用与平滑"] --> Collision["collision_monitor"] --> Rotation["rotation_safety_filter"] --> Base["底盘 /cmd_vel"]
```

`packaging/start_robot_service.sh` 启动相机、IMU、雷达、底盘、轮速 EKF，再启动 `open_server` 和 Nav2。脚本对传感器话题的等待超时仅警告；是否允许导航由服务端定位与传感器健康检查决定。`map→odom→base_link` 的 `map→odom` 当前由 AMCL 提供，`odom→base_link` 由 EKF 提供。EKF 配置里的 IMU 观测目前全部关闭。

## 规划、控制和安全

`bt_navigator` 使用 `nav_v2_replan_wait.xml` / `nav_v2_through_replan_wait.xml`，约 1 Hz 重规划；`planner_server` 使用 `SmacPlanner2D`，`smoother_server` 负责路径平滑，`controller_server` 的 `FollowPath` 使用 RPP。终点朝向由任务层处理。深度模式由环境变量选择；默认激光模式不要求深度点云。

```text
/cmd_vel_controller  ─┐
/cmd_vel_recovery    ──┼→ velocity_command_mux → /cmd_vel_nav
/cmd_vel_alignment   ─┘
→ velocity_smoother → /cmd_vel_pre_collision
→ collision_monitor → /cmd_vel_collision
→ rotation_safety_filter → /cmd_vel
```

局部 costmap 和全局 costmap 默认都接收 `/scan`；启用深度模式后，`/depth_obstacles/points` 进入局部 VoxelLayer 和全局 ObstacleLayer。`collision_monitor` 仍以激光为观测源。规划绕行取决于动态障碍是否进入全局代价地图及是否有可通行路径；近场的控制器、碰撞监控和旋转过滤器分别限制运动。

## 任务与回充

`NavigationTaskManager` 管理单点、多点和返航状态；`auto_docking_node` 与 `aruco_detector` 参与对桩，速度通过 `/cmd_vel_alignment` 进入复用器。业务层的 `task_result` 以 `attempt_id` 对应本次尝试，不能用 `is_busy=false` 推断成功。具体状态契约见 [`task_service_xiaoxin_cloud_status.md`](task_service_xiaoxin_cloud_status.md)。

## 配置入口

| 用途 | 文件 |
| --- | --- |
| 启动、节点和 CPU 亲和性 | `src/navigation/slam_control/launch/navigation.launch.py` |
| 默认激光参数 | `src/navigation/slam_control/params/nav2_params_origin.yaml` |
| 可选深度参数 | `src/navigation/slam_control/params/nav2_params_depth_obstacles.yaml` |
| 地图与定位 | `src/navigation/slam_control/launch/amcl_localization.launch.py`、`params/amcl_params.yaml` |
| 站点开关 | `src/navigation/slam_control/config/robot_site.env.sh` |
| HTTP 与任务 | `src/navigation/robot_server/robot_server/http_server_v2.py`、`navigation_task_manager.py` |

组件和参数详见 [`nav.md`](nav.md)，启动排查见 [`xiaoxin_service_startup.md`](xiaoxin_service_startup.md)。
