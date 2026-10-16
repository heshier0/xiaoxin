# 小新机器人导航功能框架

本页描述仓库当前 `slam_control/navigation.launch.py` 与 `robot_server/open_server.py`。现场是否启用可选功能，还取决于 unit 环境和站点覆盖文件。

## 主链路

```mermaid
flowchart LR
  Map["map_server /map"] --> Planner["planner_server"]
  Scan["/scan"] --> Costmap["local/global costmap"]
  AMCL["AMCL map→odom"] --> Planner
  Odom["EKF /odom"] --> Controller["controller_server RPP"]
  Planner --> BT["bt_navigator"] --> Controller
  Controller --> Mux["velocity_command_mux"]
  Recovery["behavior_server"] --> Mux
  Dock["auto_docking_node"] --> Mux
  Mux --> Smooth["velocity_smoother"] --> Collision["collision_monitor"] --> Rotation["rotation_safety_filter"] --> Base["/cmd_vel"]
```

`open_server` 当前使用 `NavigationServerV2`；正常导航的定位由 `amcl_localization.launch.py` 加载地图 YAML 并启动 AMCL。`map_server` 在定位侧，未纳入导航侧 lifecycle。底盘 `/foot_state` 经轮速节点与 EKF 生成 `/odom`。建图和地图更新仍使用 Cartographer，详见 [`slam.md`](slam.md)。

## 启动与配置

主入口为 `src/navigation/slam_control/launch/navigation.launch.py`。默认使用组合容器，生命周期节点包括 `controller_server`、`smoother_server`、`planner_server`、`behavior_server`、`bt_navigator`、`waypoint_follower`、`collision_monitor`、`velocity_smoother`。`auto_docking_node`、`aruco_detector`、`velocity_command_mux` 与 `rotation_safety_filter` 为独立节点。

| 配置 | 当前默认值 |
| --- | --- |
| `ROBOT_USE_DEPTH_OBSTACLES` | `false`；选择 `nav2_params_origin.yaml` |
| `ROBOT_USE_DEPTH_OBSTACLES=true` | 选择 `nav2_params_depth_obstacles.yaml` |
| `ROBOT_REQUIRE_DEPTH_OBSTACLES` | `false`；开启时必须同时启用深度模式 |
| 单点行为树 | `behavior_trees/nav_v2_replan_wait.xml` |
| 多点行为树 | `behavior_trees/nav_v2_through_replan_wait.xml` |
| `nav2_cpu_affinity` | `0-2` |
| `collision_monitor_cpu_affinity` | `3` |
| `rotation_safety_cpu_affinity` / `auto_docking_cpu_affinity` | `5` / `5` |

行为树路径由 launch 写入 Nav2 参数，不需在 YAML 中维护机器绝对路径。两棵行为树以 1 Hz 重新规划，受阻时等待并重试。`FollowPath` 当前直接使用 `RegulatedPurePursuitController`，没有启用 `RotationShimController`；终点 yaw 由任务层处理。`controller_server` 仍含激光前停、门洞和分段目标等定制逻辑。

## 速度和安全

```text
controller_server /cmd_vel_controller ─┐
behavior_server   /cmd_vel_recovery ────┼→ velocity_command_mux /cmd_vel_nav
alignment        /cmd_vel_alignment ────┘
→ velocity_smoother /cmd_vel_pre_collision
→ collision_monitor /cmd_vel_collision
→ rotation_safety_filter /cmd_vel
→ robot_control_node
```

`collision_monitor` 通过 `/scan` 做近场保护；`rotation_safety_filter` 位于最终 `/cmd_vel` 前。命令来源和输出话题以 launch 与 YAML 为准，不要让应用直接向最终 `/cmd_vel` 与导航链路争抢控制权。

默认局部 costmap 使用 `/scan` 的 `ObstacleLayer` 和 `InflationLayer`，全局使用静态地图、激光障碍和膨胀层。深度模式另启用局部 `depth_voxel_layer` 和全局 `depth_obstacle_layer`，输入 `/depth_obstacles/points`。RPP 的默认期望巡航速度为 `0.30 m/s`，实际速度受障碍、曲率、终点和下游安全节点限制；其余数值直接查当前 YAML。

## 停滞诊断与 bag

单点导航在 Nav2 任务仍运行、位姿连续 20 秒没有累计平移 0.08 m 或转向 0.20 rad 时，写入 `Navigation stall` 日志。该日志包含任务点、目标与当前位姿、距离、速度命令、激光数据年龄和有效点最近距离、定位状态及 bag 路径。导航 bag 默认在任务准备阶段由独立录包模块开启，停滞事件标记当前记录；跨点连续录制。正常轮次在本次离桩后重新接触充电桩且返航成功时收尾；异常尾录 10 分钟，普通任务结束后未满足返航接触判据则按充电确认超时收尾。

录制话题补齐 `/foot_state`、过滤后 IMU、急停和充电状态，保留完整频率的激光、定位、原始代价地图和各级速度命令。默认使用 Zstd 无损压缩、60 秒/100 MB 分卷、6 GB 总配额及 2 GB 磁盘预留，只清理本模块已关闭的记录。目录、配置、独立使用和回放见 [导航 bag 录制](navigation_bag_recording.md)。

## 业务接口与检查

`robot_server` 通过 `BasicNavigator` 调用 Nav2 Action；HTTP 2333 提供 `/nav_state`、导航、返航和取消等接口。导航请求还受定位健康和可选深度门禁约束。查看当前状态可运行：

```bash
curl -s http://127.0.0.1:2333/nav_state
ros2 lifecycle get /bt_navigator
ros2 topic info /cmd_vel_nav -v
```

ROS 命令须先加载目标机的 ROS 环境与 `ROS_DOMAIN_ID`。完整启动顺序见 [`xiaoxin_service_startup.md`](xiaoxin_service_startup.md)，话题表见 [`robot_ros_topics.md`](robot_ros_topics.md)。
