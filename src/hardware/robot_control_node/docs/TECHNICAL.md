# robot_control_node 技术文档

## 1. 项目概览

`robot_control_node` 是一个 ROS 2 C++ 包，核心目标是：

- 对外提供 ROS 2 控制接口（Topic / Action），把上层指令转换为底层控制帧；
- 通过 UDP 与 STM32 通信（数据帧内承载 Modbus RTU），控制底盘/头部/胸部/机械臂/灵巧手等部件，并接收反馈；
- 提供一个 Unix Domain Socket（DGRAM）本地 IPC 接口，用字符串命令触发动作（用于语音/上层进程快速对接）。

## 2. 总体架构

### 2.1 组件划分

- ROS 2 节点：
  - `Robot_Controller`（`src/robot_node.*`）：整个系统的编排者，创建各模块、注册 ROS 接口、定时下发控制、处理 UDP 回包、处理 Unix Socket 命令。
  - `HandActionServer`（`src/hand_action_server.*`）：对外提供 `hand_action` Action，内部用队列/插值器按 50Hz 下发灵巧手目标。

- 通信层：
  - `udp::UdpTransport`（`src/udp_transport.*`）：UDP socket + 接收线程；负责封装/发送 UDP 帧与回包分发（回调）。
  - Modbus：
    - `ModbusBuilder/ModbusParser`（`src/modbus.*`）：构造 Modbus RTU 读写帧、解析 0x03 读寄存器响应。
    - `modbus_reg.h`（`src/modbus_reg.h`）：设备 ID、寄存器地址、通道号等常量定义。

- 设备抽象层（Robot Units，`src/robot_unit/*`）：
  - `RobotFoot`：差速底盘（`cmd_vel` -> 左右轮 rpm），解析速度反馈并回调。
  - `RobotHead`：头部两轴步进（目标位置/增量步进/回中/查询）。
  - `RobotChest`：胸部步进（开/关门为固定目标位置）。
  - `RobotArm`：左右臂 4 关节（角度转编码并下发，回读位置）。
  - `RobotHand`：左右灵巧手 9DOF（位置/速度下发，状态批量查询与回调）。
  - `RobotBattery`：电池电压/电流/温度/SOC/SOH 查询与汇总回调。
  - `RobotAlarmInfo`：碰撞/急停/充电状态等告警寄存器解析与回调。
  - `RobotBasicInfo`：板卡信息/网络/音量等（通过系统命令/文件获取）(未使用)。

### 2.2 线程与并发

- `rclcpp::spin()`：ROS 2 主线程（默认单线程执行回调/定时器）。
- `udp::UdpTransport::recv_loop()`：独立接收线程，收到 UDP 包后回调 `RobotNode::on_udp_packet()`。
- `unix_socket::UnixSocketServer::run()`：独立线程，接收 Unix DGRAM 消息后回调 -`RobotNode::on_unix_socket_data()`。
- `hand_motion::HandMotionQueue`：左右手各一个工作线程（默认 50Hz），输出插值后的目标姿态。

各模块内部通过 `std::mutex` 做状态保护（如头部步进状态、电池状态、灵巧手状态等）。

### 2.3 架构图（Mermaid）

> 说明：该图以“控制面/通信面/设备面”分层展示。若你的 Markdown 渲染器不支持 Mermaid，可将代码块复制到支持 Mermaid 的工具/平台查看（例如大多数现代 IDE/文档站点）。

```mermaid
flowchart LR
  %% ===== Control Plane =====
  subgraph CP[控制面（ROS 2 / IPC）]
    ROSPub[上层 ROS 2 节点/CLI<br/>Topics & Actions]
    IPCClient[本地进程（语音/APP）<br/>Unix DGRAM 客户端]
  end

  %% ===== Node =====
  subgraph NODE[robot_control_node（单进程）]
    RobotNode[RobotNode<br/>src/robot_node.*]
    HandActionServer[HandActionServer<br/>src/hand_action_server.*]
    UnixSocketServer[UnixSocketServer<br/>src/unix_socket_server.*]
    MoveTimer[Move Ctrl Timer<br/>50ms]
    BatteryTimer[Battery Timer<br/>1min]
    HandStateTimer[Hand State Timer<br/>5s]
  end

  %% ===== Units =====
  subgraph UNITS[设备抽象层（Robot Units）]
    Foot[RobotFoot]
    Head[RobotHead]
    Chest[RobotChest]
    Arm[RobotArm]
    Hand[RobotHand]
    Battery[RobotBattery]
    Alarm[RobotAlarmInfo]
    Basic[RobotBasicInfo]
  end

  %% ===== Transport / Protocol =====
  subgraph COMM[通信层（UDP + Modbus RTU）]
    Udp[udp::UdpTransport<br/>src/udp_transport.*]
    Modbus[ModbusBuilder/Parser<br/>src/modbus.*]
  end

  %% ===== Hardware =====
  subgraph HW[硬件/固件侧]
    STM32[STM32 固件]
    Motors[电机/步进/驱动器]
    Sensors[电池/告警/传感器]
  end

  ROSPub -- "/cmd_vel /head_position /upgrade_request" --> RobotNode
  ROSPub -- "Action: /hand_action" --> HandActionServer

  IPCClient -- "Unix DGRAM: command string" --> UnixSocketServer
  UnixSocketServer --> RobotNode

  RobotNode --> MoveTimer
  RobotNode --> BatteryTimer
  RobotNode --> HandStateTimer

  RobotNode --> Foot
  RobotNode --> Head
  RobotNode --> Chest
  RobotNode --> Arm
  RobotNode --> Hand
  RobotNode --> Battery
  RobotNode --> Alarm
  RobotNode --> Basic

  HandActionServer --> Hand

  Foot --> Modbus
  Head --> Modbus
  Chest --> Modbus
  Arm --> Modbus
  Hand --> Modbus
  Battery --> Modbus
  Alarm --> Modbus

  Modbus --> Udp
  Udp -- "UDP payload: Modbus RTU" --> STM32
  STM32 -- "UDP 回包/上报" --> Udp
  STM32 --> Motors
  STM32 --> Sensors

  RobotNode -- "publish: /real_vel /battery_state /alarm_state /left_hand_state ..." --> ROSPub
```

## 3. 通信协议与数据流

### 3.1 UDP 帧格式（应用层）

`udp::UdpTransport::pack_udp_frame()` 将 Modbus RTU payload 封装为：

```
| channel (1B) | serial (2B) | payload (N B) | checksum8 (1B) |
```

- `channel`：逻辑通道（见 `src/robot_unit/common.hpp` 的枚举，例如 `Chassis=0x02`、`Left_arm=0x01`、`Alarm=0xFC`、`Normal=0xFE`）。
- `serial`：帧序号自增（2 字节）。
- `checksum8`：简单累加校验（channel + serial + payload 的 byte 累加）。

### 3.2 Modbus RTU（payload）

payload 为标准 Modbus RTU：

- 读保持寄存器：功能码 `0x03`（`build_modbus_rtu_read`）。
- 写单寄存器：`0x06`（2 字节数据）。
- 写多寄存器：`0x10`（>2 字节数据，按寄存器数量写入）。

寄存器/设备地址定义见 `src/modbus_reg.h`。

### 3.3 指令下发主流程（cmd_vel）

1. 上层发布 `/cmd_vel`（`geometry_msgs/msg/Twist`）。
2. `RobotNode::set_cmd_vel_cb()` 缓存目标 `v_cmd_current_ / w_cmd_current_` 和时间戳。
3. `RobotNode::on_move_ctrl_timer()`（50ms 周期）：
   - 处理超时：超过 `cmd_timeout_sec` 未更新则目标置零；
   - 进行限幅（`max_v/max_w`）与“保活/变化检测”（`cmd_send_epsilon`）；
   - 调用 `RobotFoot::move(v,w)`。
4. `RobotFoot::move()`：
   - `driveVW()` 将 `(v,w)` 转换为左右轮电机 rpm（含减速比与限幅）；
   - 对左右轮分别构造 `TARGET_SPEED` 的写寄存器帧（Modbus）；
   - 封装为 UDP 帧（`channel=Chassis`）并发出。

### 3.4 头部控制流程（head_position）

1. 上层发布 `/head_position`（`geometry_msgs/msg/Vector3`，`x`=水平，`y`=垂直，`z`忽略）。
2. `RobotNode::set_head_pos_cb()` 将 `x/y` 的档位映射为步进增量：
   - 识别 `±0.1/±0.3/±0.6/0`（映射到 `±100/±300/±600/0`）。
   - 当x/y大于1的时候，直接作为目的位置设置
3. `RobotHead::apply_step_delta()`：
   - 需要已获取当前步进位置（通过回包更新 `StepperState`）；
   - 计算新目标位置并 clamp（限位位置，限位位置通过程序开始时获取）；
   - 分别调用 `set_head_position(HEAD_H_ID, target)` / `set_head_position(HEAD_V_ID, target)`。

### 3.5 UDP 回包处理（反馈总入口）

1. `UdpTransport` 接收线程收到 UDP 包，调用 `RobotNode::on_udp_packet(pkt)`。
2. `RobotNode::on_udp_packet()`：
   - 解析 `channel=pkt[0]`；
   - `parse_udp_raw_to_modbus_frame()` 提取 Modbus RTU 帧并返回寄存器地址；
   - 若功能码不是 `0x03`（读寄存器响应）则忽略；
   - `ModbusParser::parse_modbus_response()` 得到寄存器值序列（`std::vector<int16_t>`）；
   - 按 `channel` + `device_id` 分发到对应模块的 `on_modbus_read()`。

### 3.6 电池/告警/手状态的“定时查询 + 汇总回调”

- 电池（`RobotNode::on_battery_timer()`，默认 1min）：
  - 触发一轮查询（电压/电流/温度/SOC/SOH），模块收到回包后更新状态；
  - 当 `RobotBattery::BatteryState::complete()` 时触发回调，`RobotNode` 发布 `/battery_state`。

- 灵巧手状态（`RobotNode::on_hand_state_timer()`，默认 5s）：
  - 查询左右手多个寄存器块；
  - `RobotHand::on_modbus_read()` 汇总到 `HandState` 后回调；
  - `RobotNode` 将其发布为 `/left_hand_state`、`/right_hand_state`（`sensor_msgs/msg/JointState`）。
  - 另外 `HandActionServer::setup_joint_state_publishers()` 也会发布 `left_hand/joint_states`、`right_hand/joint_states`（若你希望只保留一套 Topic，可后续做收敛）。

- 告警（`RobotAlarmInfo::on_modbus_read()`）：
  - 每次寄存器更新后立刻回调；
  - `RobotNode` 将其包装为 JSON 字符串并发布到 `/alarm_state`。

### 3.7 时序图（Mermaid）

#### 3.7.1 底盘控制（/cmd_vel -> UDP 下发）

```mermaid
sequenceDiagram
  autonumber
  participant App as 上层 ROS 2 发布者
  participant Node as RobotNode
  participant T as on_move_ctrl_timer(50ms)
  participant Foot as RobotFoot
  participant M as ModbusBuilder
  participant U as UdpTransport
  participant STM as STM32

  App->>Node: /cmd_vel(Twist)
  Node->>Node: set_cmd_vel_cb() 缓存 v/w & timestamp
  loop 每 50ms
    T->>Node: on_move_ctrl_timer()
    Node->>Node: 超时/限幅/变化检测
    Node->>Foot: move(v_target, w_target)
    Foot->>Foot: driveVW(v,w)->左右轮 rpm
    Foot->>M: build_motor_speed_frame()
    M-->>Foot: Modbus RTU 写帧(0x06/0x10)
    Foot->>U: pack_udp_frame(channel=Chassis)
    U->>STM: sendto(UDP)
  end
```

#### 3.7.2 头部控制（/head_position -> 步进目标位置）

```mermaid
sequenceDiagram
  autonumber
  participant App as 上层 ROS 2 发布者
  participant Node as RobotNode
  participant Head as RobotHead
  participant M as ModbusBuilder
  participant U as UdpTransport
  participant STM as STM32

  App->>Node: /head_position(Vector3 x,y)
  Node->>Node: level_to_step(x/y)->±100/±300/±600
  Node->>Head: apply_step_delta(horiz_delta, vert_delta)
  alt 已有 current_pos（来自回包）
    Head->>Head: clamp 并计算 target pos
    Head->>M: build_stepper_target_pos(HEAD_H/HEAD_V, target)
    M-->>Head: Modbus RTU 写帧
    Head->>U: pack_udp_frame(channel=Chassis)
    U->>STM: sendto(UDP)
  else 未获取 current_pos
    Head-->>Node: skip（no valid current position）
  end
```

#### 3.7.3 UDP 回包解析与分发（总入口）

```mermaid
sequenceDiagram
  autonumber
  participant U as UdpTransport(recv thread)
  participant Node as RobotNode
  participant P as ModbusParser
  participant Battery as RobotBattery
  participant Alarm as RobotAlarmInfo
  participant Foot as RobotFoot
  participant Head as RobotHead
  participant Hand as RobotHand
  participant Arm as RobotArm

  U-->>Node: on_udp_packet(pkt)
  Node->>Node: channel=pkt[0]
  Node->>Node: parse_udp_raw_to_modbus_frame()->(reg, frame)
  Node->>Node: op_code==0x03 ?（读寄存器响应）
  Node->>P: parse_modbus_response(frame)->values[]
  alt channel==Normal
    Node->>Battery: on_modbus_read(reg, dev, values)
  else channel==Alarm
    Node->>Alarm: on_modbus_read(reg, dev, values)
  else channel==Chassis
    alt dev 为底盘电机
      Node->>Foot: on_modbus_read(reg, dev, values)
    else dev 为头部步进
      Node->>Head: on_modbus_read(reg, dev, values)
    end
  else channel==Left_arm/Right_arm
    alt dev 为灵巧手
      Node->>Hand: on_modbus_read(channel, reg, dev, values)
    else dev 为机械臂关节
      Node->>Arm: on_modbus_read(channel, reg, dev, values)
    end
  end
```

#### 3.7.4 灵巧手动作（/hand_action -> 50Hz 插值下发）

```mermaid
sequenceDiagram
  autonumber
  participant Client as Action Client
  participant AS as HandActionServer
  participant Q as HandMotionQueue(线程, 50Hz)
  participant Hand as RobotHand
  participant M as ModbusBuilder
  participant U as UdpTransport
  participant STM as STM32

  Client->>AS: send_goal(name/open/fist/ok/pose/sequence/wave)
  AS->>AS: build_motion_from_goal()
  AS->>Q: enqueue(Motion)
  loop 50Hz 输出（每段插值）
    Q->>AS: output_pose(pose)
    AS->>Hand: set_joint_targets(positions,speeds)
    Hand->>M: build_hand_target_set_frame()
    M-->>Hand: Modbus RTU 写帧(多寄存器)
    Hand->>U: pack_udp_frame(channel=Left_arm/Right_arm)
    U->>STM: sendto(UDP)
  end
  AS-->>Client: result(success/message)
```

#### 3.7.5 Unix Socket 命令（本地 IPC -> 调用模块）

```mermaid
sequenceDiagram
  autonumber
  participant App as 本地进程
  participant S as UnixSocketServer(thread)
  participant Node as RobotNode
  participant Unit as Robot* 模块

  App->>S: sendto(Unix DGRAM, "front"/"look_left"/...)
  S-->>Node: on_unix_socket_data(data)
  Node->>Node: 解析字符串命令
  Node->>Unit: 调用对应模块 API（move/head/chest/hand/basic）
```

## 4. ROS 2 接口说明

### 4.1 Topics（订阅）

- `/cmd_vel` (`geometry_msgs/msg/Twist`)
  - `linear.x`：期望线速度（m/s）
  - `angular.z`：期望角速度（rad/s）

- `/head_position` (`geometry_msgs/msg/Vector3`)
  - `x`：水平档位（`0, ±0.1, ±0.3, ±0.6`）
  - `y`：垂直档位（`0, ±0.1, ±0.3, ±0.6`）
  - `z`：忽略

- `/upgrade_request` (`std_msgs/msg/String`)
  - JSON 字符串：`{"version":"1.2.3","file":"xxx.bin","url":"http://..."}`（当前仅打印日志，下载/刷写逻辑待实现）

### 4.2 Topics（发布）

- `/real_vel` (`geometry_msgs/msg/Twist`)：由底盘速度反馈换算得到的实际速度（目前由 `RobotFoot` 的 `TARGET_SPEED` 回读触发）。
- `/battery_state` (`sensor_msgs/msg/BatteryState`)：电池状态快照。
- `/alarm_state` (`std_msgs/msg/String`)：告警快照（JSON）。
- `/left_hand_state`、`/right_hand_state` (`sensor_msgs/msg/JointState`)：灵巧手各关节当前状态（当前以“编码值”直出，可按需求换算成弧度/角度）。
- `left_hand/joint_states`、`right_hand/joint_states` (`sensor_msgs/msg/JointState`)：由 `HandActionServer` 发布的同类状态（来源相同）。

### 4.3 Action

- `/hand_action` (`robot_control_node/action/HandAction`)
  - Goal 关键字段：
    - `hand_side`：`0`=左手，`1`=右手
    - `name`：`open|fist|ok|pose|sequence|wave`
    - `speed`：默认速度
  - `pose`：使用 `pose_positions[9]`、`pose_speeds[9]`、`duration_sec`
  - `sequence`：扁平化数组 `seq_positions`/`seq_speeds`（长度 `N*9`）+ `seq_durations[N]`
  - `wave`：`wave_axis`（`up|down|rotate`）、`wave_position`、`period_sec`、`cycles`

## 5. 参数（ROS 2 Parameters）

`RobotNode` 中声明的参数（可通过 `--ros-args -p` 覆盖）：

- 通信：
  - `unix_socket_path`（默认 `/tmp/my_asr_ipc.sock`）
  - `local_ip`（默认 `127.0.0.1`）
  - `local_port`（默认 `2000`）
  - `remote_ip`（默认 `127.0.0.1`）
  - `remote_port`（默认 `1234`）
- 底盘运动学与限幅（默认值见 `src/robot_node.cpp`）：
  - `wheel_base_m`、`wheel_diameter_m`、`gear_ratio`、`motor_rpm_limit`
  - `max_v`、`max_w`、`max_a`、`max_alpha`
- 控制逻辑：
  - `cmd_timeout_sec`：超时时间（默认 `2.0`）
  - `cmd_send_epsilon`：变化阈值（默认 `1e-4`）

## 6. 构建、运行与调试

### 6.1 构建

在 ROS 2 workspace 下：

```bash
colcon build --packages-select robot_control_node
source install/setup.bash   # 或 install/setup.zsh
```

### 6.2 运行

```bash
ros2 run robot_control_node robot_controller
```

指定通信参数示例：

```bash
ros2 run robot_control_node robot_controller --ros-args \
  -p local_ip:=192.168.1.10 -p local_port:=2000 \
  -p remote_ip:=192.168.1.20 -p remote_port:=1234
```

### 6.3 常用 CLI 测试

- 测底盘（发布一次）：
  ```bash
  ros2 topic pub -1 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.05}, angular: {z: 0.0}}'
  ```

- 测头部（发布一次，x/y 只能用档位值）：
  ```bash
  ros2 topic pub -1 /head_position geometry_msgs/msg/Vector3 '{x: 0.3, y: -0.1, z: 0.0}'
  ```

- 测灵巧手 Action（示例：左手握拳）：
  ```bash
  ros2 action send_goal /hand_action robot_control_node/action/HandAction \
    '{hand_side: 0, name: "fist", speed: 3500}'
  ```

### 6.4 Unix Socket 命令接口

默认监听 `unix_socket_path`（例如 `/tmp/my_asr_ipc.sock`），接收 ASCII 字符串命令。已实现命令示例（见 `RobotNode::on_unix_socket_data()`）：

- 运动：`front|back|left|right|stop`
- 头部：`look_left|look_right|look_up|look_down|look_front|look_reset`
- 胸部：`open|close`
- 灵巧手：`make_paper|make_fist|make_ok`
- 系统信息：`wifi|get_volume|set_volume <N>`

说明：该接口使用 Unix DGRAM（非 stream），需要用支持 DGRAM 的工具发送（例如 `socat`）。不同系统工具可用性不一，可按你的部署环境选择合适的发送方式。

## 7. 扩展开发建议

- 新增设备/寄存器：
  1) 在 `src/modbus_reg.h` 增加设备 ID/寄存器定义；
  2) 在 `ModbusBuilder` 增加构帧函数；
  3) 在对应 `Robot*` 模块实现 `query_*`、`on_modbus_read()`；
  4) 在 `RobotNode::on_udp_packet()` 分发逻辑中接入。

- 新增 ROS 接口：
  - 订阅：在 `RobotNode` 中 `create_subscription` 并在回调里调用模块 API；
  - 发布：优先让模块提供回调（如电池/告警/头部状态），由 `RobotNode` 统一转成 ROS 消息发布。
