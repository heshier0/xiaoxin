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

巡检使用的 `nav_v2_replan_wait.xml` 负责规划和跟踪，恢复统一由任务层执行。在数据有效且确认障碍或无路时，首次恢复优先顺时针探测一整圈：通过 Nav2 Spin 连续请求四段 -π/2，每段最多 30 秒，使用新鲜里程计累计实际转角并检查反向运动、平移漂移和定位/传感器健康；每段结束必须等待新扫描。一圈完成后保留探测所得代价地图并重新规划，不立即清图。整个探测与后续恢复共用原有 180 秒预算；本轮只尝试一次整圈探测，不执行倒退脱困。

探测启动及执行期间要求新鲜、完整且各方向回波有效的扫描。真实约 200° 视野或 360° 消息中后方为无效值时，不能证明旋转扫掠区安全，跳过或中止探测，不强制转满一圈。Nav2 的轮廓碰撞检查、最终速度保护、急停和防撞条继续生效；未确认旧旋转动作结束时不交接到规划/导航。

若整圈未能执行，首轮仍可在普通导航健康恢复后清图、等待新扫描并重规划。后续恢复先停车等待 5、10、15 秒，再刷新地图与重新规划；清图请求瞬时超时最多尝试三次。有效数据下同类受阻至少四次、持续至少 20 秒后，仍需最后一次新规划和实时障碍检查才能暂缓点位；行人离开或机器人取得明显进展时重置计数，数据故障不计入受阻次数。旋转受阻或转角不足不会记为完成一圈，不能据此声称已获得全向观测。

恢复预算耗尽不能证明目标不可达：数据或系统故障先结束当前尝试，再由 task_service 等待健康恢复并重试同一点。仅有效数据下的 `PERSISTENT_OBSTACLE`、`GOAL_UNREACHABLE` 允许暂缓，原路线结束后按原索引逆序补访一次，再返航。显式 `allowSkip: false` 的点持续受阻后提前返航。持续定位失效、必要观测缺失、旧动作未停止以及急停仍保持停车。返航和直接多点接口继续使用各自的树，返航暂时失败由整轮调度统一重试。详见 [任务状态契约](task_service_xiaoxin_cloud_status.md)。

到点补位使用 `nav_precision.xml` 与已有的 `PositionGoalChecker` 插件，5 厘米容差只从 `precise_goal_checker` 配置读取。普通导航关闭分段接近时不再用阶段参数覆盖自身的 14 厘米容差；精确补位不套用宽松到达回退，最终朝向由任务层对齐。规划器的终点容许偏移从 12 厘米缩小到 5 厘米，为上层 14 厘米验收保留余量；实际仍受地图分辨率和定位误差影响。连续两次补位改善不足 1 厘米且仍超差时返回 `FINALIZE_NO_PROGRESS`。逐点收尾启用时，不再重复执行队列末点收尾；收尾异常与定位失效也会明确失败。

业务层对定位暂未就绪、暂时忙及响应丢失最多尝试 4 次，等待间隔为 2、4、6 秒，保持同一 `attempt_id`。响应丢失先查询 `/nav_state?attempt_id=...`；单点导航、返航入口重复提交同一尝试返回原结果，参数冲突拒绝执行。最近 256 个尝试及所有未确认结果使用原有任务结果文件保存，机器人服务重启将未完成尝试标为 `INTERRUPTED`；task_service 可在实时健康恢复后继续后续点位或执行返航。已确认且被历史窗口淘汰的旧尝试不提供永久去重。超时或取消按尝试编号处理，未知尝试的取消记录可阻止随后迟到的请求启动。

`/nav_state` 的 `navigation.health` 提供扫描和里程计的回调接收年龄与消息时间戳年龄、定位与运动状态、Nav2 节点可见性、负载、可用内存、剩余磁盘及最近心跳错误。故障结果附带快照和可见 Nav2 进程 PID。节点暂时不在 DDS 图中不能单独证明进程退出；需结合心跳日志、进程和生命周期信息判断。该阶段监控只采集证据；2026-10-22 新增消费链门控和亲和性调整，见后述修复记录。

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

## 2026-10-21 导航与对桩恢复

普通导航恢复继续使用 180 秒预算；规划请求超时最多追加两次停车重试，重试前等待健康数据连续恢复及新扫描，并确认旧动作结束。规划超时耗尽返回 `PLANNER_TIMEOUT`，不会把通信超时当作无路直接触发旋转或后退。定位持续不健康或旧动作无法停止时仍停车退出。

2026-10-22 按用户要求恢复旧返航流程：桩前导航及相机朝向调整完成后，才开始 `ROBOT_HOME_DOCK_FINAL_TIMEOUT`（默认 180 秒）对桩计时。机器人单次返航内部不再在视觉搜索超时后重复整段接近；现有 task_service 仍可对可恢复失败进行外层重试。

对桩恢复旧版单次合法识别进入接近，按接收时刻更新视觉新鲜度，不再要求新增的三帧稳定窗口或处理前后 0.2 秒图像门槛。图像订阅队列仍为 1，检测器实例复用；`/docking/perception_status` 继续提供接受/拒绝计数和输入年龄。

该次对桩回退未调整 CPU 亲和性、碰撞检测与定位可信度阈值；后续导航消费链修改见下述修复记录。

对桩接触后续修正：`ODOM_APPROACH` 停滞后按当前桩相对位姿和可达倒车距离判断是否进入转身，不再要求本阶段前进满 20 cm；对桩活动阶段按旧流程旁路导航障碍检查，但仍要求状态/指令新鲜、速度受限，并保留急停和防撞条。首次充电接触立即停车再做稳定确认。具体边界见 [防碰撞链路](collision_protection.md)。

## 2026-10-21 整轮巡检继续与返航

`/nav_state.navigation.continuation` 提供可否交接到下一段的实时检查结果；它不替代后续路径可达性与最终速度保护。调度器保留逐点下发接口，巡检、返航和后台恢复共用调度锁。结果 ACK 及云端上报暂时失败不会丢失整轮任务；本地 SQLite 保存待处理记录及返航检查点。

task_service 重启后选择提前回桩，不重复执行结果不确定的点位动作。普通导航保持原有观测和避障约束；2026-10-22 恢复的旧版对桩旁路仅用于对桩活动阶段，现场需保证桩前及倒车区域清空。

部署验收应覆盖：可选点持续碰撞后继续下一点并回桩；必选点失败后提前回桩；短时 TF/传感器中断；ACK/云端断网后补报；低电量与新任务并发；任务服务和机器人服务重启；返航暂时受阻后的后台重试；人工取消与急停不自动恢复运动。当前开发代码不表示已经在客户机器人生效。

## 2026-10-22 消费链恢复与逆序补访

客户录包确认：原始 TF 和激光仍及时发布，但控制器使用的 TF 缓冲明显落后。新增控制器与两张地图的原生健康报告，数据异常停等恢复并继续当前点；有效数据持续受阻才允许暂缓，原路线结束后逆序补访一次。修复 RPP 在代价地图锁内阻塞等待 TF、路径点变换失败仍继续使用默认坐标等问题，并将默认 Nav2 CPU 亲和性从 `0-2` 调整为 `0,2,7`，避开 EKF/IMU 的 CPU1。

具体证据、状态边界、测试与同步部署要求见 [修复记录](navigation_data_recovery_revisit_20261022.md)。
