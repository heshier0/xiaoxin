# 小新机器人导航架构分析

本文档描述 **robot_xiaoxin 当前实际运行的导航架构**：定位前置链路、Nav2 栈各组件职责、业务层任务编排（含回充）、速度全链路与潜在冲突，并结合**养老院室内服务**场景给出优化建议。

相关源码与配置：

| 资源 | 路径 |
|------|------|
| 整机启动 | [`xiaoxin_service_startup.md`](xiaoxin_service_startup.md) |
| Topic 清单 | [`robot_ros_topics.md`](robot_ros_topics.md) |
| 导航 launch | `src/navigation/slam_control/launch/navigation.launch.py` |
| 定位 launch | `src/navigation/slam_control/launch/localization.launch.py` |
| 主参数 | `src/navigation/slam_control/params/nav2_params_origin.yaml` |
| 行为树 | `src/navigation/slam_control/behavior_trees/` |
| 定制控制器 | `src/navigation/pnc/nav2_controller/` |
| 业务入口 | `src/navigation/robot_server/robot_server/` |

更完整的栈级说明见同目录 [`nav.md`](nav.md)（若存在）。

---

## 0. 整机导航栈与前置依赖

导航 **不等于** 仅 `navigation.launch.py`。`xiaoxin.service` 在 Nav2 之前已启动感知、里程计与定位；Nav2 依赖完整 TF 链与 `/map`。

```text
/foot_state + /imu/data_raw
  → wheel_odom_from_foot → /wheel_odom
  → imu_gyro_bias_filter → /imu/data_nav
  → ekf_filter_node → /odom + odom→base_link

/scan + /imu/data_nav + /odom + pbstream
  → cartographer_node → map→odom
  → map_server → /map

map→odom→base_link + /map + /scan + /odom
  → Nav2 (navigation.launch.py)
  → robot_server HTTP / 任务队列
```

| 组件 | 启动位置 | 导航硬依赖 |
|------|----------|------------|
| `wheel_odometry_ekf.launch.py` | `start_robot_service.sh` | `/odom`、`odom→base_link` |
| `localization.launch.py` | `open_server` → `SlamProcessManager` | `map→odom`、`/map` |
| `navigation.launch.py` | `start_robot_service.sh` 末尾 | 上述全部就绪后才有意义 |

`map_server` **不在** `navigation.launch.py` 内启动，而是由 `open_server` 随 Cartographer 定位一并拉起，避免重复 map_server。

---

## 0.1 D435i 深度与 Nav2 关系（当前实现）

D435i 深度点云经 `depth_obstacle_filter` 输出 `/depth_obstacles/points`，由 Nav2 **`local_costmap.depth_voxel_layer`** 消费；FollowPath 仍使用 **RPP**（`nav2_regulated_pure_pursuit_controller`），**不是**独立的 DepthAwareController。

```text
D435i PointCloud2 → depth_obstacle_filter → /depth_obstacles/points
  → local_costmap depth_voxel_layer → RPP → velocity_smoother → collision_monitor → /cmd_vel
```

现场验证：`tools/check_depth_in_nav2_live.sh`。

---

## 1. 总体架构与速度链路

`navigation.launch.py` 启动：

- **Nav2 组合容器** `nav2_container`（CPU affinity 默认 core 3）：`controller_server`、`planner_server`、`behavior_server`、`bt_navigator`、`smoother_server`、`velocity_smoother`、`waypoint_follower`、`lifecycle_manager_navigation`
- **独立节点**（同 launch）：`auto_docking_node`、`collision_monitor`、`rotation_safety_filter`；`sim:=true` 时额外 `fake_localizition_node`

业务层 `robot_server` 通过 `BasicNavigator` 向 `bt_navigator` 发送 **`navigate_to_pose` / `navigate_through_poses`** Action；队列巡航、单点任务、回充接近段均走此接口，回充末段由 `NavigationTaskManager` 与 `auto_docking_node` 接管。

```mermaid
flowchart TB
  subgraph loc [定位层 非 Nav2 launch]
    EKF["ekf_filter_node\n/odom"]
    CART["cartographer_node\nmap→odom"]
    MS["map_server\n/map"]
  end

  subgraph app [业务层 robot_server]
    HTTP["HTTP API"]
    NTM["NavigationTaskManager"]
    Nav["BasicNavigator"]
  end

  subgraph bt [编排层]
    BTN["bt_navigator\n行为树"]
  end

  subgraph plan [规划层]
    PS["planner_server\nSmacPlanner2D"]
    SM["smoother_server\nSmoothPath 1Hz"]
  end

  subgraph exec [执行层]
    CS["controller_server\nRPP + 激光/超声停障"]
    BS["behavior_server\nSpin/BackUp/Wait..."]
  end

  subgraph safety [安全层]
    VS["velocity_smoother"]
    CM["collision_monitor"]
    RSF["rotation_safety_filter"]
  end

  subgraph dock [回充]
    AD["auto_docking_node"]
  end

  loc --> BTN
  HTTP --> NTM --> Nav
  Nav -->|"navigate_to_pose\nnavigate_through_poses"| BTN
  BTN -->|"ComputePath* 1Hz"| PS
  BTN -->|"SmoothPath"| SM
  BTN -->|"FollowPath"| CS
  BTN -->|"Spin/BackUp/Wait..."| BS
  CS -->|cmd_vel_nav| VS
  VS -->|cmd_vel_pre_collision| CM
  CM -->|cmd_vel_collision| RSF
  RSF -->|cmd_vel| Chassis["robot_controller\n底盘"]
  NTM -.->|队列终点航向/回充精调| cmd_nav["/cmd_vel_nav"]
  NTM -.->|回充直连| cmd_raw["/cmd_vel"]
  AD -->|cmd_vel_pre_collision| CM
  NTM --> AD
```

### 速度话题全链路

| 环节 | 话题 | 说明 |
|------|------|------|
| `controller_server` | `cmd_vel` → **`cmd_vel_nav`** | launch 重映射 |
| `velocity_smoother` | 订阅 `cmd_vel_nav`，发布 **`cmd_vel_pre_collision`** | `max_velocity` 上限 `[0.28, 0, 0.52]` |
| `collision_monitor` | 入 `cmd_vel_pre_collision`，出 **`cmd_vel_collision`** | 多边形减速/急停 |
| `rotation_safety_filter` | 入 `cmd_vel_collision` + 原始 `cmd_vel_pre_collision`，出 **`cmd_vel`** | 放行安全原地旋转；回充时可被 `/docking_collision_bypass` 旁路 |
| `robot_server` 任务精调 | **`/cmd_vel_nav`** | 队列点终点航向 `_direct_align_yaw` 等，仍经 smoother + collision_monitor |
| `robot_server` 回充直连 | **`/cmd_vel`** | 进入充电桩区后的精调/后退；**绕过** smoother 与 collision_monitor，仍到底盘 |
| `auto_docking_node` | **`cmd_vel_pre_collision`** | 后退入桩；经完整安全链 |

---

## 2. bt_navigator — 行为树导航编排器

### 是什么

`bt_navigator` 按 XML 行为树周期调用 `planner_server`、`smoother_server`、`controller_server`、`behavior_server` 与代价地图服务。对外 Action：`navigate_to_pose`、`navigate_through_poses`。

### 当前行为树（`navigation.launch.py` 注入）

| 场景 | 行为树文件 | 重规划 | 路径平滑 | FollowPath 目标检查器 | 恢复 |
|------|-----------|--------|----------|----------------------|------|
| 单点导航（默认） | `behavior_trees/single.xml` | **1 Hz** | **SmoothPath** | **`position_goal_checker`** | BackUp / Spin / DriveOnHeading |
| 多点巡航 | `behavior_trees/multiple.xml` | **1 Hz** | **SmoothPath** | **`position_goal_checker`** | 同左（无 DriveOnHeading 在 RoundRobin 末） |
| 回充 Nav2 段 | `behavior_trees/go_home.xml` | **1 Hz** | 无 | **`precise_goal_checker`** | **仅清图 + Wait**，无 BackUp/Spin |

> **与旧版文档差异**：主 BT 已从 3 Hz 改为 **1 Hz**；`single.xml` 与 `multiple.xml` 均插入 **SmoothPath**；单点导航默认用 **position_goal_checker**（Nav2 只负责到点 XY，航向由任务层后处理）。

**single.xml / multiple.xml 主循环：**

```
RecoveryNode
├── PipelineSequence
│   ├── RateController(1 Hz)
│   │   ├── ComputePathToPose / ComputePathThroughPoses (GridBased)
│   │   └── SmoothPath (simple_smoother, max 0.4s)
│   └── FollowPath (FollowPath, position_goal_checker)
│       └── 失败 → 清 costmap + BackUp(0.10m)
└── RoundRobin: 清图 / BackUp / Spin(0.20) / [DriveOnHeading] / Wait
```

**go_home.xml**：接近充电桩的 Nav2 段；避免 BackUp 在桩区后退；末段对齐与入桩不在 BT 内完成。

### 如何调用

| 调用方 | 方式 | 时机 |
|--------|------|------|
| `NavigationTaskManager` 队列 | `goThroughPoses` + `multiple.xml` | 巡检/多点队列 |
| `NavigationTaskManager` 单点 | `goToPose` + 默认 `single.xml` | 单点任务 |
| `NavigationTaskManager.run_go_home_task` | 虚拟 approach → `go_home.xml` → 直连精调 → `auto_docking_node` | 回充 |
| 队列终点航向 | Nav2 完成后 `_direct_align_yaw` → `/cmd_vel_nav` | `final_goal_yaw_managed_by_post_spin: true` |

---

## 3. planner_server — 全局路径规划

在 **global_costmap**（`map` 帧）上搜索路径，插件 **`GridBased` → SmacPlanner2D**。

| 参数 | 当前值 | 含义 |
|------|--------|------|
| `use_astar` | `true` | A\* 搜索 |
| `motion_model_for_search` | `MOORE` | 8 邻域，差速底盘 |
| `allow_unknown` | `false` | 不穿越未知格 |
| `cost_travel_multiplier` | **`10.0`** | 膨胀代价权重（路径倾向通道中线） |
| `tolerance` | **`0.12` m** | 目标不可达时的最近安全点容差 |

**global_costmap**：`StaticLayer`（`/map`）+ `ObstacleLayer`（`/scan`）+ `InflationLayer`（**`inflation_radius: 0.75`**）。

行为树 **1 Hz** 调用 `ComputePathToPose` / `ComputePathThroughPoses`；结果经 **SmoothPath** 再交给 `FollowPath`。

---

## 4. controller_server — 局部路径跟踪与场景控制

定制版 `nav2_controller::ControllerServer`，**10 Hz** 跟踪路径，发布 `cmd_vel_nav`。

### 4.1 控制器插件：Regulated Pure Pursuit（无 RotationShim）

当前 **仅** 启用 RPP，不再使用 `RotationShimController` 外层包装：

| 能力 | 参数 | 当前值 |
|------|------|--------|
| 巡航线速度 | `desired_linear_vel` | **0.20 m/s** |
| 前瞻 | `lookahead_dist` / `min` / `max` | 0.85 / 0.60 / 1.20 m |
| 接近减速 | `approach_velocity_scaling_dist` | **0.35 m** |
| 碰撞预测 | `use_collision_detection` | `true`，`max_allowed_time_to_collision_up_to_carrot: 1.0` |
| 起步朝向修正 | `use_rotate_to_heading` | `true`，`rotate_to_goal_heading: false` |
| 终点旋转 | — | **不由 RPP 做**；`rotate_to_goal_heading: false` |
| 倒车 | `allow_reversing` | **`false`**（倒车仅回充流程） |

### 4.2 目标检查器（BT 选用）

| 检查器 | xy 容差 | yaw 容差 | 使用场景 |
|--------|---------|----------|----------|
| `position_goal_checker` | **0.14 m** | 3.14（忽略） | **`single.xml` / `multiple.xml`** |
| `precise_goal_checker` | 0.05 m | 0.08 rad | **`go_home.xml`** |
| `general_goal_checker` | 0.12 m | 0.18 rad | 备用 |

控制器层还有 **`final_goal_*`** 与 **`final_goal_yaw_managed_by_post_spin: true`**：队列点 Nav2 以位置完成为主，终点 yaw 交给 `NavigationTaskManager` 原地对齐。

### 4.3 定制 C++ 逻辑

| 模块 | 当前配置 | 行为 |
|------|----------|------|
| **前向激光停障** | `front_stop_base_distance: 0.33`，`front_stop_speed_gain: 0.80` | 路径障碍簇过近限速/停车 |
| **超声辅助** | `/ultrasonic_ranges` | 前进 1/5、后退 2/3/4 号探头过近零速 |
| **门洞/场景** | **`generic_realtime_avoidance_only: true`** | **关闭** doorway transit、走廊贴墙等；仅「跟线 + 路径激光急停」 |
| **doorway transit** | 参数保留，`doorway_transit_active: false` | 若关闭 `generic_realtime_avoidance_only` 后可启用过门状态机 |
| **分段目标** | `staged_goal_mode: false` | 关闭 staging 接近 |

> `hybrid_controller_enabled` 在 YAML 中存在，**C++ 未读取**，为无效项。

### 4.4 进度检查

`SimpleProgressChecker`：**18 s** 内位移 < 3 cm 且转角 < 0.04 rad → BT 恢复。

---

## 5. smoother_server — 路径平滑

`smoother_server` 加载 **`simple_smoother`**。当前 **`single.xml` / `multiple.xml` 在每次 1 Hz 重规划后调用 `SmoothPath`**（`max_smoothing_duration: 0.4` s），再交给 `FollowPath`。`go_home.xml` **不** 调用平滑。

---

## 6. behavior_server — 脱困与恢复行为

| 插件 | BT 典型用法 |
|------|-------------|
| `BackUp` | FollowPath 失败后退 0.10 m；RoundRobin 0.12 m |
| `Spin` | 旋转 0.20 rad（**`go_home.xml` 不用**） |
| `DriveOnHeading` | 前进 0.08 m（仅 `single.xml`） |
| `Wait` | 等待代价地图更新 |

`global_frame: odom`，`max_rotational_vel: 0.3 rad/s`。

恢复行为发布 **`cmd_vel`**（容器内未重映射到 `cmd_vel_nav`），**不经过** `velocity_smoother` 与 `collision_monitor`，与 Nav2 跟线速度链并行，依赖 behavior 自带碰撞检测。

---

## 7. collision_monitor 与 rotation_safety_filter

### collision_monitor

激光 + 车体前方多边形，**始终**处理经 smoother 的速度：

| 区域 | 动作 | 当前比例 |
|------|------|----------|
| `SlowdownFront` | slowdown | **× 0.68** |
| `StopNearWide` | slowdown | **× 0.55** |
| `StopFrontCenter` | **stop** | 正前方急停 |

数据源 `/scan`；`cmd_vel_pre_collision` → `cmd_vel_collision`。

### rotation_safety_filter

当 collision_monitor 把**原地旋转**角速度压接近 0 时，对比原始 `cmd_vel_pre_collision` 与激光扫掠区，必要时**恢复角速度**。回充精调时 `NavigationTaskManager` 可发布 **`/docking_collision_bypass=true`** 旁路此过滤。

---

## 8. 回充与 auto_docking_node

回充是 **业务层多阶段状态机**，不是单一 Nav2 任务。

```text
run_go_home_task
├── 若距 tag ≤ home_dock_direct_control_radius
│   └── 取消 Nav2 → 直连 _direct_home_dock_align_from_any_pose → auto_docking
├── 否则（可选）虚拟 approach 点 → go_home.xml (Nav2)
├── Nav2 空闲 → docking_collision_bypass → 直连精调（纵/横/_yaw 分步）
├── _ensure_home_docking_pose（必要时 go_home.xml 微调）
└── auto_docking_node（/start_docking_aligned 服务）
      APPROACHING → ROTATING → DOCKING(后退) → CHARGING
      速度发布到 cmd_vel_pre_collision；状态 /docking/status
```

| 阶段 | 控制方式 | 速度出口 |
|------|----------|----------|
| 远场接近 | Nav2 + `go_home.xml` | `cmd_vel_nav` → 安全链 → `/cmd_vel` |
| 充电桩区精调 | `NavigationTaskManager._direct_*` | `/cmd_vel_nav` 或 bypass 时 **`/cmd_vel`** |
| 后退入桩 | `auto_docking_node` | **`cmd_vel_pre_collision`** → 安全链 |

`auto_docking_node` 订阅 `/odom`、`/alarm_state`（充电确认）；与 Nav2 并发时依赖任务状态机（`DOCKING` / `NAVIGATING` 互斥）。

---

## 9. 策略调用时序（队列单点任务）

以 `single.xml` 送物为例：

```
1. HTTP → NavigationTaskManager → goToPose()
2. bt_navigator 加载 single.xml
3. [循环 1 Hz] planner_server: A* → smoother_server: SmoothPath
4. controller_server: FollowPath 10Hz (position_goal_checker)
     → RPP + 激光前向停障 (generic_realtime_avoidance_only)
5. velocity_smoother → collision_monitor → rotation_safety_filter → 底盘
6. 若 18s 无进展 / FollowPath 异常 → behavior_server 恢复
7. Nav2 位置到达 → NavigationTaskManager._direct_align_yaw (cmd_vel_nav)
8. 任务成功
```

多点巡航（`multiple.xml`）：`RemovePassedGoals` 半径 **0.20 m**；中间点不卡航向；每段终点仍可由任务层做 yaw 后处理。

---

## 10. 潜在冲突与重叠

### 10.1 三层前向安全

| 层级 | 机制 |
|------|------|
| RPP | 代价地图碰撞预测 + 曲率/代价限速 |
| controller 激光 | 路径障碍簇 + `front_stop_*` |
| collision_monitor | 硬多边形 stop/slowdown → rotation_safety_filter 补救旋转 |

### 10.2 多条速度入口

| 入口 | 经过 smoother | 经过 collision_monitor | 风险 |
|------|---------------|------------------------|------|
| Nav2 跟线 | 是 | 是 | 正常巡航 |
| behavior 恢复 | **否** | **否** | 与跟线链并行，窄道 Spin 需保守 |
| 任务层 `/cmd_vel_nav` | 是 | 是 | 与 Nav2 并发需 motion 锁 |
| 回充 `/cmd_vel` | **否** | **否** | 仅充电桩区；依赖任务状态互斥 |
| auto_docking | 否（入口在 pre_collision） | 是 | 后退仍受碰撞监控 |

### 10.3 规划 vs 实时停障

`generic_realtime_avoidance_only: true` 时路径上近障可**直接零速**，不做过门居中；动态行人依赖 `/scan` 进入 costmap（`observation_persistence` 局部 0.25 s / 全局 0.35 s）。

### 10.4 参数/开关不一致

| 项 | 问题 |
|----|------|
| `hybrid_controller_enabled` | YAML 有，代码未实现 |
| `doorway_transit_*` | 在 `generic_realtime_avoidance_only: true` 下闲置 |
| `staged_goal_mode: false` | 与大量 staging 注释并存，易误解 |
| `single.xml` 名 vs 实际 | 文件名 `single` 但用 **position** 而非 precise checker |

---

## 11. 养老院场景优化建议

环境特点：**窄走廊、多房门、轮椅/行人、地面反光**。以下基于**当前参数**（巡航 **0.20 m/s**，smoother 上限 **0.28 m/s**）。

### 11.1 速度与舒适（高优先级）

| 建议 | 做法 | 理由 |
|------|------|------|
| 分区限速 | 任务层或 SpeedLimit 按区域限制 | 近老人 **0.12–0.18 m/s**，开阔区用满 0.20 m/s |
| 软化加减速 | 略降 `velocity_smoother` 的 `max_accel` / `max_decel` | 减少起步惊吓 |
| 减少 Spin 恢复 | 缩小 `spin_dist` 或 RoundRobin 优先 Wait+重规划 | 1.2–1.5 m 走廊内 Spin 0.20 rad 仍偏大 |

### 11.2 门洞与窄道（高优先级）

| 建议 | 做法 | 理由 |
|------|------|------|
| 试点门洞逻辑 | `generic_realtime_avoidance_only: false` | 0.7–0.9 m 门洞居中优于纯停障 |
| 地图维护 | 门框膨胀与 footprint 一致 | 减轻 RPP 误停 |
| 队列 vs 进门 | 巡航 `multiple.xml`；需要严航向时任务层 `_direct_align_yaw` | 与当前「位置到达 + 后处理 yaw」一致 |

### 11.3 动态障碍（中高优先级）

| 建议 | 做法 |
|------|------|
| 拉长进展超时 | `movement_time_allowance` 18→25 s |
| 略增障碍持久 | `observation_persistence` 0.25→0.4 s（局部） |
| 人员密集区 | 业务层降速或暂停；**无专用人体检测** |

### 11.4 安全冗余（中优先级）

| 建议 | 做法 |
|------|------|
| 联调停障阈值 | `front_stop_*`、RPP 碰撞时间、`StopFrontCenter` 尺寸 |
| 保留 rotation_safety_filter | 窄道掉头必要 |
| 回充区 | 保持 `go_home.xml` 无 BackUp；精调阶段 `docking_collision_bypass` 仅在必要时开启 |

### 11.5 不建议

- 盲目增大 `inflation_radius`（全局已 0.75 m，再大易规划失败）
- 关闭 `collision_monitor`
- 在人员密集区全局加大 BackUp/Spin

---

## 12. 快速对照表

| 组件 | 一句话 | 主策略 | 谁调用 | 何时活跃 |
|------|--------|--------|--------|----------|
| **Cartographer + map_server** | 定位与静态地图 | scan + IMU + odom 融合 | `open_server` | 定位模式全程 |
| **bt_navigator** | 导航总指挥 | 1 Hz 重规划 + SmoothPath + 跟线 + 恢复 | `robot_server` Action | 有 Nav2 导航任务 |
| **planner_server** | 全局算路 | SmacPlanner2D A\* | BT `ComputePath*` | 1 Hz |
| **smoother_server** | 路径平滑 | SimpleSmoother | BT `SmoothPath` | single/multiple 每次重规划 |
| **controller_server** | 跟线发速 | RPP 0.20 m/s + 激光/超声停障 | BT `FollowPath` | 跟线 10 Hz |
| **behavior_server** | 脱困动作 | BackUp / Spin / Wait | BT 恢复 | 失败时；**不经** smoother/CM |
| **collision_monitor** | 速度安全闸 | 激光多边形 | 速度管道 | smoother 之后始终 |
| **rotation_safety_filter** | 旋转补救 | 激光扫掠区检查 | 速度管道 | CM 之后 |
| **auto_docking_node** | 后退入桩 | 状态机 + `/alarm_state` | 服务 + 任务层 | 回充末段 |
| **NavigationTaskManager** | 任务编排 | 队列/回充/直连精调 | HTTP | 全部业务导航 |

---

## 13. 相关文档

- [`robot_ros_topics.md`](robot_ros_topics.md) — Topic 与消息类型清单
- [`xiaoxin_service_startup.md`](xiaoxin_service_startup.md) — 整机服务启动与依赖
- [`nav.md`](nav.md) — 全栈插件与部署检查（若存在）
- 参数中文注释 — `src/navigation/slam_control/params/nav2_params_origin.yaml`

---

*文档基于当前工作区源码、`nav2_params_origin.yaml` 与 `behavior_trees/*.xml` 整理；参数或 BT 变更时请同步更新本节。*
