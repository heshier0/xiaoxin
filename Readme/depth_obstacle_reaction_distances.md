# 动态障碍（人挡前方）反应距离分层说明

本文说明：当有人站在机器人行驶正前方时，**各层分别在多远、以什么方式反应**。适用于当前栈：

```text
激光 / 深度 → costmap → 1 Hz 全局重规划 → RPP → controller_server 激光停障 → collision_monitor → /cmd_vel
```

相关配置：`src/navigation/slam_control/params/nav2_params_depth_obstacles.yaml`  
放障现场测试：[`depth_obstacle_field_test.md`](depth_obstacle_field_test.md)  
架构总览：[`navigation_architecture_analysis.md`](navigation_architecture_analysis.md) §0.1

**重要**：当前没有 DepthAwareController。系统**不是**“到 X 米主动打方向绕人”，而是 **重规划改路径 + 近场减速/停车**。

---

## 1. 一句话结论

| 距离（约） | 发生什么 | 会不会主动转向 |
|------------|----------|----------------|
| **2.2–2.8 m** | 激光 / 深度开始“看见”人 | 一般不立刻转 |
| **~1 s 内** | 全局路径 **1 Hz 重规划**（激光已标进 global costmap 时） | 有绕行通道时路径变弯，RPP 跟随 |
| **0.86 m 内** | `collision_monitor` 前方减速区（激光） | 减速，不是绕 |
| **0.35 m 内** | RPP 代价限速（local costmap，含深度） | 明显减速 |
| **0.33–0.50 m** | `controller_server` 前向停障（激光） | **停车** |
| **0.41–0.60 m** | `collision_monitor` 正前急停区（激光） | **停车** |

---

## 2. 时间轴示意

```text
距离远 ──────────────────────────────────────────→ 距离近

~2.8m          ~1s 内              ~0.86m        ~0.35m      ~0.33–0.6m
  │               │                   │              │              │
激光看见人    1Hz 重规划尝试绕路    激光减速区    RPP 代价减速   停车
(全局)        (有路才弯路径)      (monitor)     (local+深度)   (激光为主)
```

---

## 3. 感知层：多远“看见”？

### 3.1 激光（主导全局重规划）

global / local 的 `obstacle_layer` 使用 `/scan`：

| 图层 | `obstacle_max_range` | 用途 |
|------|----------------------|------|
| local costmap | **2.8 m** | 局部障碍 + RPP |
| global costmap | **3.2 m** | **全局重规划** |

global costmap 的动态障碍**仅来自激光**，不含 `/depth_obstacles/points`。  
人腿/躯干被激光打到时，最远约 **2.8 m** 起会进入 global costmap。

### 3.2 深度（仅 local costmap）

`depth_voxel_layer` 订阅 `/depth_obstacles/points`：

| 参数 | 值 |
|------|-----|
| `obstacle_min_range` | **0.45 m** |
| `obstacle_max_range` | **2.2 m** |
| `min_obstacle_height` | **0.12 m** |

深度在 **0.45–2.2 m** 标进 **local costmap**，用于 RPP 减速与碰撞预测，**不直接参与 global 重规划**。

---

## 4. 规划层：多远 / 何时“重规划绕路”？

单点导航行为树 `src/navigation/slam_control/behavior_trees/single.xml`：

- `RateController hz="1.0"` → **固定每 1 秒**调用 `ComputePathToPose` 重算全局路径
- **不是**“人到某距离才触发重规划”

含义：

1. 人一旦被激光写入 global costmap，**下一次规划（≤约 1 s）**会尝试绕开
2. 若两侧无通道（窄道、人挡正中），规划可能仍是“顶到人前”的路径 → 表现是**直行后近场停车**
3. `inflation_radius`：局部 **0.58 m**、全局 **0.75 m**，规划会把障碍再扩一圈；有效绕行宽度需大于机身 + 膨胀

**绕人转弯**在行为上 = 重规划后的 `/plan` 变弯，RPP 跟踪新路径，**没有独立的“X 米开始转向”参数**。

---

## 5. 控制层：减速与停车（≠ 转向）

### 5.1 RPP（Regulated Pure Pursuit）

| 参数 | 值 | 含义 |
|------|-----|------|
| `desired_linear_vel` | 0.20 m/s | 巡航期望速度 |
| `lookahead_dist` | 0.85 m（0.6–1.2 可调） | 前瞻距离 |
| `cost_scaling_dist` | **0.35 m** | 距膨胀障碍小于此值开始压线速度 |
| `use_cost_regulated_linear_velocity_scaling` | true | 按 local costmap 代价减速 |
| `max_allowed_time_to_collision_up_to_carrot` | **1.0 s** | 沿当前速度向前投影碰撞检测时长 |
| `use_collision_detection` | true | 预测轨迹碰撞则限速/停 |

碰撞预测距离 ≈ `min(前瞻距离, 速度 × 1.0 s)`。以 0.2 m/s 巡航时，投影约 **0.2 m** 量级，**不是** 2 m 外就躲。

RPP **不选择**“向左绕还是向右绕”，只跟踪已有路径。

### 5.2 定制 `controller_server`（激光前向停障）

| 参数 | 值 |
|------|-----|
| `front_stop_base_distance` | **0.33 m** |
| `front_stop_speed_gain` | **0.80** |

正前方路径上激光点簇停车阈值：

```text
FRONT_STOP_DISTANCE ≈ 0.33 + 0.80 × 当前线速度
```

| 线速度 | 约停车距离 |
|--------|------------|
| 0.20 m/s | **0.49 m** |
| 0.10 m/s | **0.41 m** |

依据 **`/scan`**，不是深度点云。

### 5.3 collision_monitor（最后一道，激光）

观测源仅 **`/scan`**。

| 区域 | 前方 x 范围（base_link） | 动作 |
|------|--------------------------|------|
| SlowdownFront | 约 **0.40–0.86 m** | 减速（×0.68） |
| StopNearWide | 约 **0.40–0.56 m** | 减速（×0.55） |
| StopFrontCenter | 约 **0.41–0.60 m** | **停车** |

---

## 6. 场景对照

### 6.1 开阔地，人挡正中，两侧可绕

1. **~2–3 m**：激光看见 → global costmap 更新  
2. **≤约 1 s**：重规划，路径侧向绕开  
3. 机器人沿弯路径行驶，**看起来像提前绕人**  

实际“开始转”的时刻取决于 **1 Hz 重规划周期** 和 **激光是否打到人**，不是固定距离。

### 6.2 窄道，人挡正中

1. 远处可能仍保持直行路径  
2. **0.86 m 内**开始减速（collision_monitor）  
3. **0.35 m 内** RPP 代价限速（深度可加强近场）  
4. **0.33–0.6 m** 停车  

**不会**在 1.5 m 外主动侧向绕人。

### 6.3 人从侧面切入正前（动态）

- 激光 +（近场）深度进入 local costmap  
- collision_monitor 与 `front_stop` 以激光为主  
- 障碍离开后需等 costmap 清除（`observation_persistence` 约 0.05–0.25 s 量级）再恢复  

---

## 7. 常见问题对照表

| 问题 | 当前答案 |
|------|----------|
| 多远开始**判断**要绕？ | 激光约 **2.8 m** 进 global costmap；**每 1 s** 重规划，非距离触发 |
| 多远开始**转向**？ | **无固定距离**；仅当重规划后 `/plan` 变弯时 RPP 跟随转向 |
| 多远开始**减速/停车**？ | 减速约 **0.35–0.86 m**；停车约 **0.33–0.6 m**（激光为主） |
| 深度相机作用？ | **0.45–2.2 m** 标 local 障碍；**不驱动** global 重规划 |
| 为何装了深度还不提前绕人？ | 绕路靠 **global planner + 激光**；深度主要加强 **近场** local 反应 |

---

## 8. 若希望“更远就开始绕人”

需超出当前 RPP + 1 Hz 重规划方案，例如：

1. **深度接入 global costmap**（或融合层），让人更早进入重规划  
2. 提高重规划频率或改为 **path invalid / 障碍触发** 重规划  
3. 实现 **DepthAwareController**（`nav2_core::Controller`），在控制器内按前方扇区 clearance 选角速度  

详见 [`navigation_architecture_analysis.md`](navigation_architecture_analysis.md) §0.1 与放障测试文档 T6。

---

## 9. 现场快速观测命令

```bash
# 全局路径是否在绕
ros2 topic echo /plan --once

# local costmap 是否在更新
ros2 topic hz /local_costmap/costmap --window 5

# 深度 filter 是否看见人
ros2 topic echo /depth_obstacle_filter/status --once

# 速度链是否被压住
ros2 topic echo /cmd_vel_nav
ros2 topic echo /cmd_vel_collision
```
