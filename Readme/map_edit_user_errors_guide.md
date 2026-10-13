# map_edit 弹窗与错误说明（使用者参考）

当前默认：`ROBOT_USE_DEPTH_OBSTACLES=false`、`ROBOT_REQUIRE_DEPTH_OBSTACLES=false`。因此默认激光导航不要求界面显示 `Depth: Ready`；本页 3.1、3.2 的深度拒绝提示只适用于启用相应深度模式/门禁的现场配置。日常导航定位当前为 AMCL。

本文面向 **map_edit / map_edit_pc** 日常操作，说明常见弹窗、原因与避免方法。

| 版本 | 启动方式 | 地图目录 |
|------|----------|----------|
| PC 版 | `~/robot_xiaoxin_ws/tools/map_edit_pc/run.sh` | 默认 `map_edit_pc/maps` 或 `robot_xiaoxin_ws/maps` |
| 机器人 ROS 版 | `ros2 run map_edit map_edit_node` | 由 `slam_control` 配置 |

**维护说明**：界面与功能以 `src/navigation/map_edit/map_edit/` 为准；改完后执行 `./tools/map_edit_pc/sync_from_map_edit.sh` 同步到 PC 版。

map_edit 通过两条链路与机器人通信：

- **HTTP API**（默认端口 **2333**）：导航、建图、保存地图、位姿等
- **rosbridge**（默认端口 **9091**）：地图栅格 `/map`、激光等实时显示

---

## 1. 使用前先看界面，不必等弹窗

| 界面元素 | 含义 |
|----------|------|
| 底部 **状态** | 机器人任务状态（空闲 / 导航中 / 充电等） |
| **Depth:** 一行 | 深度相机 pipeline 是否 Ready（新版 PC 版 / ROS 版） |
| 状态栏短消息 | 操作进度、失败摘要 |

**建议习惯**：下发导航前确认机器人状态和定位已就绪；仅在启用深度门禁时还需确认 **Depth: Ready**。深度相关错误 30 秒内不会重复弹窗，以 Depth 状态行为准。

---

## 2. 连接类弹窗

### 2.1 「提示」— 请输入机器人 IP 地址

| 项目 | 说明 |
|------|------|
| **何时出现** | 点击重连时 IP 输入框为空 |
| **原因** | 未填写机器人地址 |
| **避免** | 填写正确 IP（常见 `192.168.42.1` 或现场分配地址）后重连 |

### 2.2 「连接失败」— 无法连接到 Rosbridge

| 项目 | 说明 |
|------|------|
| **何时出现** | websocket 连接 `IP:9091` 失败 |
| **原因** | 机器人未开机；IP 错误；rosbridge 未启动；PC 与机器人不在同一网段；防火墙 |
| **避免** | 确认能 `ping` 通机器人；整机服务 `xiaoxin.service` 已 active；检查 `MAP_EDIT_ROSBRIDGE_PORT`（默认 9091） |

**说明**：HTTP 可能仍部分可用，但地图/激光不更新，需修好 rosbridge。

### 2.3 「错误」— 连接服务端失败（设定初始位姿时）

| 项目 | 说明 |
|------|------|
| **何时出现** | 重定位模式下调用 `/set_initial_pose` 网络异常 |
| **原因** | HTTP 2333 不可达或超时 |
| **避免** | 确认 `curl http://<IP>:2333/nav_state` 有返回；检查 IP 与端口 `MAP_EDIT_API_PORT` |

---

## 3. 导航类弹窗（最常见）

以下错误来自 robot_server 拒绝导航请求。PC 版弹窗标题可能为 **「深度状态」** 或 **「错误」**。

### 3.1 `depth_obstacles_not_ready` — 深度未就绪

| 项目 | 说明 |
|------|------|
| **弹窗示例** | `导航请求被拒绝：depth_obstacles_not_ready` |
| **含义** | 系统要求深度避障链路就绪，但当前 **pipeline 不健康** 或 **状态太久没更新** |
| **常见原因** | ① 刚重启机器人，D435i 尚未稳定；② 深度相机/filter 异常；③ 机器人软件版本较旧（status 5s 一次易过期）；④ 从未收到 `/depth_obstacle_filter/status` |
| **避免** | 等待 **Depth: Ready**（约 5–15 s）；确认 D435i 正常；升级机器人 `robot_server` + `realsense_bringup` |
| **自查** | `curl http://<IP>:2333/depth_obstacle_status`，看 `pipeline_ready`、`reason`（`stale` / `pipeline_not_ready` / `missing`） |

详见 [`depth_obstacle_field_test.md`](depth_obstacle_field_test.md) 基线检查。

**注意**：前方 **没有障碍点**（`output_points=0`）**不应**再报此错误；若仍报，多为 stale 或相机未起。

### 3.2 `depth_false_obstacle` — 正前方有误障（启动 sanity）

| 项目 | 说明 |
|------|------|
| **弹窗示例** | `导航请求被拒绝：depth_false_obstacle` |
| **含义** | 深度链路已 Ready，但 **正前走廊** 检测到较多障碍点，防止误启动 |
| **常见原因** | 人/箱子站在机器人正前 0.4–1.2 m；地面反光/杂点误检 |
| **避免** | 清空正前 0.8 m 通道再点导航；让人后退；检查 filter 是否误检 |
| **与上条区别** | 相机 **是好的**，是 **场景** 不通过 |

### 3.3 `Robot localization is not ready` — 定位未就绪

| 项目 | 说明 |
|------|------|
| **何时出现** | 单点导航 / 多点 / 返航 |
| **原因** | 无可靠 `map→base_link`；位姿跳变；需重定位 |
| **避免** | 在地图上 **右键拖拽** 设定初始位姿；等待定位稳定后再导航；确认 AMCL / 地图已加载 |

### 3.4 `Robot is busy` — 机器人忙

| 项目 | 说明 |
|------|------|
| **何时出现** | 已有导航、对接、取消中等 |
| **原因** | 上一次任务未结束 |
| **避免** | 先点 **取消导航**，等状态回到「空闲」再下发 |

### 3.5 「错误」— 导航 / 返航 / 多点导航失败: 无法连接服务器

| 项目 | 说明 |
|------|------|
| **原因** | HTTP 请求失败（超时、断网、robot_server 未起） |
| **避免** | 检查 2333 端口；`systemctl is-active xiaoxin.service`；同一局域网 |

### 3.6 其他 HTTP 错误（较少弹窗，多在状态栏）

| error 字段 | 含义 | 避免 |
|------------|------|------|
| `No pose` | 请求体缺少位姿 | 重新选点再发 |
| `Invalid format` / `Invalid waypoint entry` | 多点格式错误 | 检查工位列表数据 |
| `Static map not yet received` | 可达性检测时服务端无静态地图 | 等定位与 map_server 就绪 |

---

## 4. 取消导航

### 「错误」— 取消导航失败，请检查服务端连接

| 原因 | HTTP `/cancel_navigation` 失败 |
| **避免** | 同 §3.5 检查连接与服务状态 |

---

## 5. 工位与导航操作提示（非服务端错误）

| 弹窗 | 原因 | 避免 |
|------|------|------|
| 请先在列表中选中一个点位 | 未选工位就点单点导航 | 先在左侧列表选中 |
| 工位列表为空 | 无已保存工位 | 地图右键添加点并保存 |
| 未找到工位 tag_0，无法返航 | 缺少充电/home 点 | 添加名为 `tag_0` 的工位 |
| 工位列表为空，无法发布任务 | 多点队列为空 | 先添加工位 |
| 当前只有充电点 tag_0… | 除 home 外无其他点 | 添加业务工位 |
| 尚未获取到机器人位姿 | 重定位前无位姿 | 等待连接或手动重定位 |
| 请先选择一个点位 / 无点可保存 | 本地编辑操作前提不满足 | 按提示先选点 |

---

## 6. 可达性校验

### 「提示」— 恭喜！所有工位均验证为可达

信息提示，非错误。

### 「校验报告」— 检测到 N 个工位不可达…

| 项目 | 说明 |
|------|------|
| **含义** | 静态地图路径规划无法到达这些点 |
| **原因** | 点在障碍物上、膨胀层外、地图过时、通道被堵 |
| **避免** | 调整工位坐标；更新地图；清理现场障碍后重试 |

---

## 7. 地图与建图

### 7.1 保存地图

| 弹窗 | 原因 | 避免 |
|------|------|------|
| INFO — 保存成功 | 正常 | — |
| 警告 — 保存失败: … | 服务端 `/save_map` 失败 | 查机器人日志；是否在建图模式 |
| 错误 — 保存点失败 | 本地 YAML 写入失败 | 检查地图目录权限与磁盘 |

### 7.2 建图 / 更新地图

| 弹窗 | 原因 | 避免 |
|------|------|------|
| 当前已处于建图模式，请勿重复操作 | 重复点开始建图 | 先保存或重启流程 |
| info — 已进入建图模式 | 成功 | — |
| 错误 — 失败。请检查服务端日志 | `/start_mapping` 或 `/update_mapping` 失败 | 机器人是否在充电/忙；SlamProcessManager 日志 |

### 7.3 切换地图

| 弹窗 | 原因 | 避免 |
|------|------|------|
| 切换地图失败: … | `/change_map` 返回 error | 地图名是否存在；定位服务是否允许切换 |

### 7.4 加载本地地图失败

通常 **不弹窗**，仅在控制台打印 `[map_edit] 未找到默认地图…`。  
**避免**：将 `xxx.yaml` + `xxx.pgm` 放入 maps 目录，或设置 `MAP_EDIT_DEFAULT_MAP`。

---

## 8. 重定位（初始位姿）

| 弹窗 | 原因 | 避免 |
|------|------|------|
| 成功 — 初始位姿已设定 | 正常 | — |
| 失败 — 设定初始位姿失败 | HTTP 非 200 | 看 response 正文；重试 |
| 错误 — 连接服务端失败 | 网络问题 | 同 §2.3 |

重定位后建议等待 **数秒**，状态栏坐标稳定再导航。

---

## 9. 按操作场景的推荐流程

### 9.1 日常单点导航

```text
1. 确认 IP 已连接，地图与机器人位置显示正常
2. Depth: Ready（若显示 Not Ready / Stale，等待或排查相机）
3. 状态为「空闲」
4. 正前方 0.8 m 内无人无箱
5. 选中工位 → 下发导航
```

### 9.2 返航充电

```text
1. 存在 tag_0
2. 满足 §9.1 的 Depth 与空闲条件
3. 点返航
```

### 9.3 整机刚重启后

```text
等待 15–30 s → Depth: Ready → 必要时重定位 → 再导航
```

---

## 10. 快速诊断命令（给维护人员）

在 PC 上（将 IP 换成机器人地址）：

```bash
# 服务是否在线
curl -s --max-time 3 http://192.168.42.1:2333/nav_state | python3 -m json.tool

# 深度门禁状态（与 map_edit Depth 行一致）
curl -s http://192.168.42.1:2333/depth_obstacle_status | python3 -m json.tool

# 当前位姿
curl -s http://192.168.42.1:2333/current_pose | python3 -m json.tool
```

---

## 11. 调试环境变量（仅维护人员）

在机器人 `robot_site.env.sh` 或启动环境中修改，**需重启 `xiaoxin.service`**：

| 变量 | 默认 | 效果 |
|------|------|------|
| `ROBOT_REQUIRE_DEPTH_OBSTACLES` | `true` | `false` 时不再因深度未就绪拒绝导航（不推荐量产） |
| `ROBOT_DEPTH_SANITY_REQUIRE_CLEAR_ON_START` | `true` | `false` 时不再因正前有点云拒绝启动（不解决 not_ready） |
| `ROBOT_DEPTH_STATUS_MAX_AGE` | `10` | 增大可缓解 status 过期误报 |

PC 端 `config.env`：

| 变量 | 默认 | 说明 |
|------|------|------|
| `MAP_EDIT_ROBOT_IP` | `192.168.42.1` | 机器人 IP |
| `MAP_EDIT_API_PORT` | `2333` | HTTP API |
| `MAP_EDIT_ROSBRIDGE_PORT` | `9091` | 地图 websocket |

---

## 12. 相关文档

| 文档 | 内容 |
|------|------|
| [`depth_obstacle_field_test.md`](depth_obstacle_field_test.md) | 深度放障现场测试 |
| [`depth_obstacle_reaction_distances.md`](depth_obstacle_reaction_distances.md) | 遇障距离与重规划说明 |
| [`navigation_architecture_analysis.md`](navigation_architecture_analysis.md) | 导航架构总览 |

---

## 13. 错误速查表

| 弹窗关键词 / error | 严重程度 | 一句话原因 | 首选处理 |
|--------------------|----------|------------|----------|
| depth_obstacles_not_ready | 高 | 深度链路未 Ready 或状态过期 | 等 Depth: Ready；查相机与服务 |
| depth_false_obstacle | 高 | 正前有人/物 | 清空正前通道 |
| Robot localization is not ready | 高 | 未定位 | 重定位 |
| Robot is busy | 中 | 上一任务未结束 | 取消导航 |
| 无法连接服务器 / Rosbridge | 高 | 网络或服务 | 查 IP、端口、xiaoxin.service |
| 不可达工位 | 中 | 地图/点位问题 | 改点位或地图 |
| 保存/建图失败 | 中 | 服务端或模式不对 | 查日志 |
| 请先选中点位 | 低 | 操作顺序 | 按提示操作 |

若遇本文未列出的错误字符串，请记录弹窗全文与当时 **Depth 状态行**、**机器人状态**，联系维护人员并附上 `curl …/depth_obstacle_status` 输出。
