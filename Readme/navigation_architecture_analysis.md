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

### 2026-10-20 导航恢复与故障证据

V2 的单点巡检和队列段共用任务管理层的分级恢复，旧队列运动恢复仍禁用。恢复预算从首次故障开始计算，为 180 秒；明显无运动达到 20 秒时取消当前动作后进入恢复。正常持续有进展的导航不会因恢复计时提前中断；再次故障时若预算耗尽则停车等待调度。ROS 服务和动作响应另有有限等待，交接前必须确认上一动作结束；取消和急停优先退出。

巡检使用的 `nav_v2_replan_wait.xml` 只负责规划和跟踪，恢复统一由任务层执行，避免行为树与任务层重复清图和重试。恢复依次为：清理代价地图、等待新扫描并重新规划；相对进入恢复时的朝向分别探测左右约 15°，每次重新规划；满足轨迹与后方观测条件时沿原路后退；最后再规划一次。恢复耗尽后停车，以 `RECOVERY_EXHAUSTED` 上报失败，`navigation.recovery.state=waiting_dispatch`。本次采用停车报警等待调度，不自动改变返航策略。返航和直接多点接口仍使用各自的树，不叠加巡检的运动恢复。

后退最多 20 厘米、速度 0.035 m/s，仅允许近期里程计连续记录的直线走廊；没有记录、路径弯曲、定位失效、里程计或扫描过期、后方无效回波或障碍都会阻止后退。旋转走 Nav2 行为服务器，后退继续经过速度复用及碰撞保护，均不启用对桩旁路。定位或传感器故障先取消并停车，有限等待健康恢复；不通过清图或脱困运动恢复定位。狭窄通道仍使用已有外廓与安全距离，未放宽保护。

到点补位使用 `nav_precision.xml` 与已有的 `PositionGoalChecker` 插件，5 厘米容差只从 `precise_goal_checker` 配置读取。普通导航关闭分段接近时不再用阶段参数覆盖自身的 14 厘米容差；精确补位不套用宽松到达回退，最终朝向由任务层对齐。规划器的终点容许偏移从 12 厘米缩小到 5 厘米，为上层 14 厘米验收保留余量；实际仍受地图分辨率和定位误差影响。连续两次补位改善不足 1 厘米且仍超差时返回 `FINALIZE_NO_PROGRESS`。逐点收尾启用时，不再重复执行队列末点收尾；收尾异常与定位失效也会明确失败。

业务层对定位暂未就绪、暂时忙及响应丢失最多尝试 4 次，等待间隔为 2、4、6 秒，保持同一 `attempt_id`。响应丢失先查询 `/nav_state?attempt_id=...`；单点导航、返航入口重复提交同一尝试返回原结果，参数冲突拒绝执行。最近 256 个尝试及所有未确认结果使用原有任务结果文件保存，服务重启将未完成尝试标为 `INTERRUPTED`，不会自行续跑。已确认且被历史窗口淘汰的旧尝试不提供永久去重。超时或取消按尝试编号处理，未知尝试的取消记录可阻止随后迟到的请求启动。

`/nav_state` 的 `navigation.health` 提供扫描和里程计的回调接收年龄与消息时间戳年龄、定位与运动状态、Nav2 节点可见性、负载、可用内存、剩余磁盘及最近心跳错误。故障结果附带快照和可见 Nav2 进程 PID。节点暂时不在 DDS 图中不能单独证明进程退出；需结合心跳日志、进程和生命周期信息判断。监控只采集证据，未修改心跳超时、CPU 亲和性或资源配置。

客户日志 `robot_log_1020_2` 的失败窗口抽查 50 帧激光：扫描角度约 360°，但后方扇区每帧 699 条射线均无有效距离，因此本版本会安全跳过后退；不能仅凭角度覆盖就宣称后退已可用，也不能把这些无效回波当空闲区域。普通导航只检查已有扫描可用性，脱困运动才检查更严格的完整扫描与后方观测条件。

本次包含 `nav2_controller` C++ 修改，部署时必须重新编译该包并同步 Python 与行为树，不能只复制 Python 文件。实际旋转、后退、狭窄通道和断网场景仍须在实机受控环境验收。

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
