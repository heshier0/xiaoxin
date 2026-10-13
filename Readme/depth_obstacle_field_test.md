# D435i 深度放障现场测试

适用范围：这是可选深度模式的放障验收方案。测试前在目标机确认 `ROBOT_USE_DEPTH_OBSTACLES=true`，Nav2 已加载 `nav2_params_depth_obstacles.yaml`；如需验证导航前拒绝行为，还要确认 `ROBOT_REQUIRE_DEPTH_OBSTACLES=true`。仓库默认两者均为 `false`。当前深度模式同时在局部和全局 costmap 加入深度障碍，本文原测试矩阵偏重局部层，观察绕行时也应记录全局 costmap。

本文档用于验证：**深度相机 → `depth_obstacle_filter` → 局部/全局 costmap → RPP** 整条链路是否按预期工作，并判断是否需要进入 **DepthAwareController** 阶段。

相关配置与架构见：

| 资源 | 路径 |
|------|------|
| 架构说明 | [`navigation_architecture_analysis.md`](navigation_architecture_analysis.md) §0.1 |
| 深度 Nav2 参数 | `src/navigation/slam_control/params/nav2_params_depth_obstacles.yaml` |
| 深度 filter 配置 | `src/drivers/realsense_bringup/config/camera_config.yaml` |
| 在线检查脚本 | `tools/check_depth_in_nav2_live.sh` |

当前控制器仍为 **RPP**（`nav2_regulated_pure_pursuit_controller`），不是 DepthAwareController。

---

## 0. 测试前准备

### 0.1 环境

- 机器人已完成定位，`xiaoxin.service` 为 `active`
- 测试区域：开阔区 + 可绕行通道（建议净宽 ≥ 1.2 m）
- 障碍道具建议：
  - **纸箱**（高 30–80 cm）：挡深度、激光可能漏检
  - **椅子 / 人形立牌**：动态或腿高障碍
  - **锥桶**：仅激光可见时的对照

### 0.2 建议录制 bag

```bash
ros2 bag record -o bag_obstacle_test_$(date +%H%M%S) \
  /tf /odom /scan /cmd_vel_controller /cmd_vel_nav /cmd_vel_pre_collision /cmd_vel_collision /cmd_vel \
  /local_costmap/costmap /global_costmap/costmap /plan /depth_obstacles/points \
  /depth_obstacle_filter/status /bypass_events
```

### 0.3 基线检查（空场景、无障碍）

在机器人上执行：

```bash
source /opt/ros/humble/setup.bash && source ~/robot_xiaoxin_ws/install/setup.bash
~/robot_xiaoxin_ws/tools/check_depth_in_nav2_live.sh
curl -s http://127.0.0.1:2333/depth_obstacle_status | python3 -m json.tool
```

**基线通过标准**

| 检查项 | 通过标准 |
|--------|----------|
| local costmap 插件 | 包含 `depth_voxel_layer` |
| depth status | `pipeline_ready=true`，`output_points=0`，`front_corridor_points=0` |
| status 频率 | `/depth_obstacle_filter/status` ≥ 0.8 Hz |
| 障碍点云 | `/depth_obstacles/points` 有稳定频率（空场景可为 0 点但 topic 正常） |
| 控制器 | `FollowPath.plugin` = `RegulatedPurePursuitController` |
| HTTP gate | `gate_error=null`，`state=ready` |

任一不通过时，先修复深度链路，再进行放障测试。

---

## 1. 坐标系与摆放说明

所有俯视图均以 **`base_link`** 为原点：

- **+X**：机器人正前方
- **+Y**：机器人左侧
- 单位：**米（m）**

机器人 footprint 约：前缘 x ≈ +0.37 m，后缘 x ≈ -0.24 m，半宽 y ≈ ±0.30 m。

深度 filter 统计的 **前方走廊**（`front_corridor_points`）：

```text
x ∈ [0.40, 1.20] m
|y| ≤ 0.35 m
z ∈ [0.08, 0.80] m
```

深度模式中 `depth_voxel_layer` 标记距离：**0.45–2.2 m**；障碍高度有效窗：**0.12–1.2 m**。全局 `depth_obstacle_layer` 另按深度 YAML 中的参数标记。

---

## 2. 障碍摆放示意图（俯视图）

### 2.1 T2：正前障碍 + 目标在障碍后方（感知是否“看见”）

```text
                    +Y (左)
                      ↑
                      |
         ·············|···············
         ·  通道      |               ·
         ·            |               ·
         ·     [箱]   |    ★ Goal     ·
         ·      ■     |   (x≈2.0)     ·
         ·   (0.8,0)  |               ·
         ·············|···············
                      |
    ──────────────────●──────────────────→ +X (前)
                   base_link
                 [机器人俯视]

图例：● 机器人原点  ■ 纸箱约 40cm 宽  ★ 导航目标点
```

| 要素 | 建议坐标（base_link） |
|------|------------------------|
| 障碍中心 | **(0.80, 0.00)** |
| 障碍尺寸 | 宽约 0.40 m，高约 0.50 m |
| 目标点 | **(2.00, 0.00)** 或 map 系下沿当前朝向前方 2 m |

```mermaid
flowchart LR
  subgraph field["T2 俯视图 (base_link)"]
    direction TB
    R["机器人 ● (0,0)"]
    O["障碍 ■ (0.8, 0)"]
    G["目标 ★ (2.0, 0)"]
    R -->|"0.8m"| O -->|"~1.2m"| G
  end
```

---

### 2.2 T3：正前障碍 + 目标在障碍侧方（是否会绕）

障碍仍在正前；目标改到左侧或右侧，迫使 global planner 绕障。

```text
                      +Y (左)
                        ↑
           ★ Goal       |
        (0.8, +1.5)     |
                        |
              [箱]      |
               ■        |
            (0.8, 0)    |
                        |
      ──────────────────●──────────────→ +X
                     base_link

备选：Goal 放右侧 (0.8, -1.5)
```

| 要素 | 建议坐标（base_link） |
|------|------------------------|
| 障碍中心 | **(0.80, 0.00)** |
| 目标点 A | **(0.80, +1.50)** 左侧 |
| 目标点 B | **(0.80, -1.50)** 右侧 |

**期望**：`/plan` 弯曲绕开障碍；机器人沿新路径到达。若 plan 已绕开但车体不动，说明 RPP 绕障能力偏弱。

---

### 2.3 T4：偏置障碍（局部 costmap，不挡正中）

```text
                      +Y (左)
                        ↑
                        |  [箱]
                        |   ■
                        | (1.0, +0.4)
                        |
                        |        ★ Goal (3.0, 0)
      ──────────────────●──────────────→ +X
                     base_link
```

| 要素 | 建议坐标（base_link） |
|------|------------------------|
| 障碍中心 | **(1.00, +0.40)** |
| 目标点 | **(3.00, 0.00)** |

**期望**：通道正中仍可通行；costmap 仅在障碍侧有标记，不应无故封死整段路。

---

### 2.4 T5：低矮障碍（深度为主）

```text
      ──────────────────●──────────────→ +X
                     base_link
                        |
                   [低箱] ■  高 20–35 cm
                    (0.7, 0)
                        |
                     ★ Goal (2.5, 0)
```

| 要素 | 建议坐标（base_link） |
|------|------------------------|
| 障碍中心 | **(0.70, 0.00)** |
| 障碍高度 | **0.20–0.35 m**（激光可能打不到） |
| 目标点 | **(2.50, 0.00)** |

**期望**：`output_points > 0`；减速 / 停车 / 绕行。低于 0.12 m 的物体可能漏检。

---

### 2.5 T6：动态障碍（人 / 推车）

```text
      障碍从侧方进入
            ↘
             ■ 动态
              \
               \
    ────────────●────────────→ +X  机器人直行
             base_link
```

| 阶段 | 操作 |
|------|------|
| 初始 | 机器人以约 0.15–0.20 m/s 直行 |
| 触发 | 在距机器人 **1.5–2.0 m** 时，障碍从 **左侧或右侧** 切入正前走廊 |
| 结束 | 障碍离开正前后观察是否恢复 |

**说明**：`collision_monitor` 当前主要订阅 **`/scan`**，不是深度点云。动态测试可能由激光、costmap 或两者共同触发，需结合 bag 区分。

---

### 2.6 T7：撤障恢复

在 T2 或 T3 停车后：

1. 撤走正前方障碍
2. 等待 **3–5 s**
3. 观察是否自动继续；若无，重新下发同一目标

**期望**：`output_points → 0`，costmap 前方代价消退，机器人恢复运动或重规划成功。

---

## 3. 测试矩阵

| 编号 | 场景 | 障碍位置 | 导航方式 | 主要验证层 |
|------|------|----------|----------|------------|
| T1 | 空场景 | 无 | 单点 3–5 m | 无误检、gate 不拦 |
| T2 | 正前静态障碍 | (0.8, 0) | 目标在障碍后 | depth filter + costmap |
| T3 | 正前静态障碍 | (0.8, 0) | 目标在侧方 | planner + RPP |
| T4 | 偏左障碍 | (1.0, +0.4) | 目标正前 3 m | 局部 costmap |
| T5 | 低矮障碍 | (0.7, 0)，高 20–35 cm | 单点 | 深度高度窗 |
| T6 | 动态障碍 | 侧向切入 | 单点直行 | 减速 / 停车 / 恢复 |
| T7 | 撤障 | T2/T3 后撤箱 | 继续或重发 | costmap 清除 |

---

## 4. 分步操作与判断标准

### T1：空场景（回归）

1. 清空前方 2 m 走廊
2. map_edit 下发单点导航 3–5 m
3. 观察 Depth 状态栏或 `GET /depth_obstacle_status`

| 结果 | 判定 |
|------|------|
| 通过 | 导航启动；无 `depth_obstacles_not_ready` / `depth_false_obstacle`；行驶平稳 |
| 失败 | 空场景仍 `depth_false_obstacle` → 调 filter/gate；仍 `not_ready` → 查 status 心跳 |

---

### T2：正前障碍 + 目标在障碍后方

**操作**：按 §2.1 摆放；目标在障碍后 1–2 m；下发导航。

**并行观测**：

```bash
ros2 topic echo /depth_obstacle_filter/status --once
ros2 topic hz /local_costmap/costmap --window 5
```

**感知层通过**

| 信号 | 标准 |
|------|------|
| `output_points` | > 0 |
| `front_corridor_points` | > 0 |
| `closest_x` | 约 0.6–1.0 m（与摆放距离误差 < 0.25 m） |
| `pipeline_ready` | `true` |
| local costmap | 障碍前方出现障碍格 / 高代价 |

**行为层通过**（满足其一即可）

- **绕障**：路径重规划，绕开后到达
- **停住**：在障碍前约 0.4–0.8 m 稳定停车，不顶箱、不反复抖动

**失败**

| 现象 | 可能原因 |
|------|----------|
| 有箱但 `output_points=0` | TF、高度窗、filter 距离窗 |
| 有点云但 costmap 无标记 | `depth_voxel_layer` |
| 顶箱 | collision_monitor / 速度链 |

**注意**：若在 **下发导航前** 正前方已摆箱，可能触发 **sanity gate**（`depth_false_obstacle`）。可暂时移箱完成下发，或在导航过程中测 T2 行为。

---

### T3：正前障碍 + 目标在侧方（是否会绕）

**操作**：按 §2.2；目标 (0.8, ±1.5)。

| 结果 | 判定 |
|------|------|
| 通过 | `/plan` 绕开；机器人沿新路径到达 |
| 需升级控制器 | costmap 与 plan 已绕开，但车体长期停住 → 考虑 DepthAwareController 或调 planner/RPP |
| 失败 | 反复规划仍贴障、通道被封 → inflation / footprint / 通道宽度 |

---

### T4：偏置障碍

**操作**：按 §2.3。

| 结果 | 判定 |
|------|------|
| 通过 | 正常到达或略减速通过；障碍仅在一侧标记 |
| 失败 | 无故停车 → `inflation_radius=0.58 m` 可能封路 |

---

### T5：低矮障碍

**操作**：按 §2.4。

| 结果 | 判定 |
|------|------|
| 通过 | `output_points > 0`；减速 / 停车 / 绕行 |
| 失败 | 无反应 → 实物高度低于 `min_obstacle_height=0.12 m` |

---

### T6：动态障碍

**操作**：按 §2.5。

| 结果 | 判定 |
|------|------|
| 通过 | 障碍进入时减速或停车；离开后恢复或重规划 |
| 失败 | 撞上；或障碍离开后长期停住（costmap 清除慢） |

---

### T7：撤障恢复

**操作**：按 §2.6。

| 结果 | 判定 |
|------|------|
| 通过 | `output_points→0`；costmap 消退；恢复行驶 |
| 失败 | 空场景仍有点云；costmap 长期不清 |

---

## 5. 结果归类总表

| 结论 | 典型现象 | 含义 | 下一步 |
|------|----------|------|--------|
| **感知 OK** | 有障时 `output_points>0`，costmap 有标记 | 深度已进 Nav2 | 继续调控制 |
| **感知 FAIL** | 有障仍 `output_points=0` | filter / TF / 高度 | 查 D435i 与 filter |
| **规划 OK** | `/plan` 绕开障碍 | global planner 正常 | 查 RPP |
| **控制偏弱** | plan 绕开但车停住 | RPP 绕障有限 | 调 RPP 或 DepthAwareController |
| **只会停不会绕** | T3 稳定复现 | 缺主动绕障 | 新 Controller 或换 planner |
| **误检** | 空场景 `front_corridor_points>3` | filter / gate | 调 filter 参数 |
| **顶障** | 碰到障碍仍前进 | 最后安全层失效 | 查 collision_monitor |

---

## 6. 关键参数速查

| 参数 | 当前值 | 含义 |
|------|--------|------|
| filter 前方走廊 | x: 0.4–1.2 m，\|y\|≤0.35 m | `front_corridor_points` 统计区 |
| 导航前 sanity gate | `front_corridor_points > 3` 或 `closest_x < 0.8 m` | 下发前拒绝（`depth_false_obstacle`） |
| depth_voxel 距离 | 0.45–2.2 m | costmap 标记范围 |
| 障碍高度 | 0.12–1.2 m | 过低可能漏检 |
| RPP `desired_linear_vel` | 0.30 m/s | 巡航期望速度，实际受限速链约束 |
| inflation_radius | 0.58 m | 窄道易“封路” |
| collision_monitor 源 | `/scan` | 不直接吃深度点云 |

---

## 7. 最小验收（约 15 分钟）

1. **基线**：空场景 `pipeline_ready=true`，导航 3 m 成功  
2. **T2**：正前 0.8 m 放箱 → `output_points>0` + costmap 有障 + 停车或绕行  
3. **T3**：侧向目标 → 是否绕开（判断要不要 DepthAwareController）  
4. **T7**：撤箱 → 恢复行驶  

**整机可接受**：T1 + T2 感知与停车 OK，T3 能绕或能停且不顶障。  
**建议进入 DepthAwareController**：T2 感知 OK，T3 多次只会停、从不绕。

---

## 8. 将 base_link 坐标落到 map 系（map_edit 下发用）

map_edit 使用 **map** 坐标。摆放时若已知机器人位姿 `(x_r, y_r, θ)`：

```text
x_map = x_r + Δx·cos(θ) - Δy·sin(θ)
y_map = y_r + Δx·sin(θ) + Δy·cos(θ)
```

其中 `(Δx, Δy)` 为本文 **base_link** 表中的障碍或目标偏移。

**示例**：机器人位于 map (1.0, 2.0)，朝向 θ=0（朝 +X_map）：

| 物体 | base_link | map 坐标 |
|------|-----------|----------|
| T2 障碍 | (0.8, 0) | (1.8, 2.0) |
| T2 目标 | (2.0, 0) | (3.0, 2.0) |
| T3 目标左 | (0.8, 1.5) | (1.8, 3.5) |

可在 map_edit 中先确认机器人箭头朝向，再按上表换算点位。
