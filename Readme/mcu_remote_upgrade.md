# MCU 远程升级流程与通信协议

本文说明小新机器人 RK3588 与 STM32 之间的 MCU 远程升级流程、HTTP/ROS 接口、UDP 帧格式、寄存器填充方法、进度解析及状态查询方式。内容以仓库当前实现为准。

## 1. 系统职责

| 模块 | 职责 |
| --- | --- |
| 云端或调用方 | 提供固件下载地址、文件名、版本和可选的 `requestId` |
| task service | 下载固件、原子落盘、提供 HTTP 文件服务、发布升级请求、订阅并缓存升级状态 |
| `robot_control_node` | 校验文件名和固件、生成 UDP/Modbus 指令、解析 STM32 应答和进度、发布 `/upgrade_status` |
| STM32 | 接收升级指令，通过 HTTP 下载固件；必要时通过 Y-Modem 传输给下挂设备 |

端口 4 上的 Y23、Y28 以及两个蓝牙 MCU 不在本协议范围内。

## 2. 端到端流程

```text
云端 POST /stm32Upgrade
  │
  ├─ task service 校验请求和并发状态
  ├─ 下载固件到临时 .part 文件
  ├─ 校验非空和 64 MiB 上限
  ├─ os.replace 原子发布到 /home/user/upgraded
  ├─ HTTP 4333 对外提供 /<firmware>
  └─ 发布 /upgrade_request
          │
          ▼
robot_control_node
  ├─ 解析文件名，确定 type/port/IDs
  ├─ 读取固件，计算长度和 16 位累加和
  ├─ 生成 111 字节升级帧
  └─ UDP 发给 STM32
          │
          ├─ STM32 返回写应答
          ├─ STM32 上报 HTTP 下载进度
          └─ STM32 上报各目标设备的 Y-Modem 进度
                  │
                  ▼
robot_control_node 发布 /upgrade_status
  │
  └─ task service 缓存状态，供 GET /stm32Upgrade/status 查询
```

每次只允许一个升级请求。达到 `REJECTED`、`TRANSFER_COMPLETED` 或 `FAILED` 后，task service 才接受下一次升级。

## 3. task service HTTP 接口

### 3.1 提交升级

```http
POST /stm32Upgrade
Content-Type: application/json
```

请求示例：

```json
{
  "requestId": "ota-20261027-001",
  "fileName": "Y17_l_cp.bin",
  "fileVer": "v1.2.0",
  "fileUrl": "https://server.example/firmware/Y17_l_cp.bin"
}
```

| 字段 | 必填 | 说明 |
| --- | --- | --- |
| `requestId` | 否 | 1–64 个字母、数字、`.`、`_`、`:`、`-`；省略时自动生成 |
| `fileName` | 是 | HTTP 文件名，同时用于确定 MCU 类型、串口和设备地址 |
| `fileVer` | 是 | 业务版本；当前不写入 STM32 寄存器 |
| `fileUrl` | 条件必填 | 云端固件地址；若本地已有同名文件可省略 |

请求成功只代表升级请求已经提交，不代表 STM32 已接收或升级完成：

```json
{
  "code": 0,
  "msg": "升级请求已提交，可通过状态接口查询进度",
  "data": {
    "requestId": "ota-20261027-001",
    "file": "Y17_l_cp.bin",
    "state": "REQUESTED",
    "step": "task service 已提交升级请求"
  }
}
```

### 3.2 查询状态

```http
GET /stm32Upgrade/status?requestId=ota-20261027-001
```

不传 `requestId` 时返回 task service 缓存的最近一条升级状态。

### 3.3 固件 HTTP 服务

固件保存在：

```text
/home/user/upgraded/<fileName>
```

STM32 使用以下地址下载：

```text
http://<upgrade_server_host>:<upgrade_http_port>/<fileName>
```

默认 `upgrade_server_host` 取 `robot_control_node.local_ip`，默认 `upgrade_http_port=4333`。这两个值必须是 STM32 实际可以访问的地址和端口。HTTP 下载超时由 `upgrade_http_timeout_sec` 控制，默认 120 秒。

## 4. ROS 接口

### 4.1 `/upgrade_request`

消息类型：`std_msgs/msg/String`，内容是 JSON：

```json
{
  "requestId": "ota-20261027-001",
  "version": "v1.2.0",
  "file": "Y17_l_cp.bin",
  "url": "/home/user/upgraded"
}
```

`url` 是 RK3588 本地固件目录，不是 STM32 的 HTTP URL。STM32 使用的 HTTP 主机和端口来自 ROS 参数。

### 4.2 `/upgrade_status`

消息类型：`std_msgs/msg/String`。发布端使用可靠、`transient_local` QoS，可通过以下命令观察：

```bash
ros2 topic echo /upgrade_status --qos-durability transient_local
```

主要状态：

| `state` | 含义 |
| --- | --- |
| `REQUESTED` | task service 已提交请求，仅存在于 HTTP 状态缓存 |
| `COMMAND_SENT` | UDP 数据报已发送，尚未确认 STM32 处理 |
| `COMMAND_ACKNOWLEDGED` | 收到 STM32 的 Modbus 写应答 |
| `HTTP_DOWNLOADING` | STM32 正在通过 HTTP 下载固件 |
| `YMODEM_TRANSFERRING` | STM32 正在向某个下挂设备传输固件 |
| `TRANSFER_COMPLETED` | HTTP 下载达到 98%；不等待 Y-Modem 完成 |
| `FAILED` | STM32 报告失败或本地发送失败 |
| `REJECTED` | 请求字段、文件名、文件或并发状态不合法 |

进度消息示例：

```json
{
  "requestId": "ota-20261027-001",
  "state": "YMODEM_TRANSFERRING",
  "step": "STM32 正在通过 Y-Modem 传输固件",
  "file": "Y17_l_cp.bin",
  "deviceType": 17,
  "port": 1,
  "targetIds": [101, 102],
  "completedIds": [101],
  "deviceAddress": 102,
  "stage": 2,
  "percent": 54,
  "checksum": 64234,
  "fileSize": 26472,
  "commandAcknowledged": true,
  "finished": false
}
```

## 5. 文件名与目标映射

文件名不区分大小写，写入升级命令时保留原始拼写。文件名必须是 ASCII，最长 31 字节，扩展名为 `.bin`。

| 文件名前缀 | 类型 `0x302` | 串口 `0x306` | 设备地址 |
| --- | ---: | ---: | --- |
| `Y17_l_*` | 17 | 1 | 101、102 |
| `Y17_r_*` | 17 | 3 | 201、202 |
| `Y18_l_*` | 18 | 1 | 103、104 |
| `Y18_r_*` | 18 | 3 | 203、204 |
| `Y02_l_*` | 2 | 1 | 2 |
| `Y02_r_*` | 2 | 3 | 1 |
| `Y19_*` | 19 | 0 | 1 |
| `Y15_*` | 15 | 2 | 1、2 |
| `Y25_*` | 25 | 2 | 3、4、5 |

例如：

- `Y17_l_cp.bin`：左臂串口，一条命令同时填入地址 101、102。
- `Y17_r_v2.bin`：右臂串口，一条命令同时填入地址 201、202。
- `Y25_release.bin`：底盘串口，一条命令填入地址 3、4、5。

以下名称会被拒绝：

- `Y17_cp.bin`：没有方向，无法确定串口。
- `Y17_left_cp.bin`：方向标记不符合 `_l_`/`_r_` 格式。
- `Y23_*.bin`、`Y28_*.bin`：当前协议不支持。
- 非 ASCII、超过 31 字节或不以 `.bin` 结尾的文件名。

## 6. 固件长度和校验

`robot_control_node` 按二进制读取整个固件：

```text
file_size = 固件总字节数
checksum16 = 所有固件字节相加后 & 0xFFFF
```

空文件或超过 4 GiB 的文件会被拒绝。task service 的下载上限更严格，为 64 MiB。

## 7. 下发 UDP 帧

### 7.1 整帧布局

| 整帧偏移 | 长度 | 字段 |
| ---: | ---: | --- |
| 0 | 1 | 帧头 `FE` |
| 1–2 | 2 | 流水号，大端；当前兼容帧为 `00 01` |
| 3–109 | 107 | Modbus RTU 请求 |
| 110 | 1 | 外层 8 位累加和 |

外层累加和：

```text
checksum8 = sum(frame[0:110]) & 0xFF
```

### 7.2 Modbus 头

| 整帧偏移 | 内容 | 说明 |
| ---: | --- | --- |
| 3 | `01` | 从站地址 |
| 4 | `10` | 写多个寄存器 |
| 5–6 | `03 00` | 起始地址 `0x0300` |
| 7–8 | `00 30` | 声明 48 个寄存器 |
| 9 | `60` | 声明 96 字节 |
| 10–107 | 98 字节 | 实际寄存器映像 |
| 108–109 | CRC16 | Modbus CRC，低字节在前 |

这里存在协议兼容特例：Modbus 头声明 48 个寄存器、96 字节，但实际携带 98 字节。CRC 覆盖从整帧偏移 3 到 107 的全部 Modbus 内容。不要将其改成标准的 `0x31/0x62`，否则会偏离 STM32 现网协议和基准样例。

### 7.3 寄存器映像填充

寄存器映像从整帧偏移 10 开始，共 98 字节：

| 寄存器 | 映像偏移 | 长度 | 填充值 |
| --- | ---: | ---: | --- |
| `0x300` | 0 | 2 | `0x0001`，启动升级 |
| `0x301` | 2 | 2 | `0x0000`，初始进度 |
| `0x302` | 4 | 2 | 文件名映射出的设备类型 |
| `0x303` | 6 | 2 | 固件 `checksum16` |
| `0x304` | 8 | 2 | 文件长度高 16 位 |
| `0x305` | 10 | 2 | 文件长度低 16 位 |
| `0x306` | 12 | 2 | 串口：0 STM32 本机、1 左臂、2 底盘、3 右臂 |
| `0x307` | 14 | 2 | 目标设备数量 |
| `0x308`–`0x30F` | 16 | 16 | 最多 8 个设备地址，其余填 `0x0000` |
| `0x310` | 32 | 2 | HTTP 端口 |
| `0x311` 起 | 34 | 32 | HTTP 主机/IP，ASCII，末尾补零 |
| 其后 | 66 | 32 | 固件文件名，ASCII，末尾补零 |

所有数值寄存器均按大端填写。例如 Y25 固件：

```text
type       = 25       -> 00 19
port       = 2        -> 00 02
count      = 3        -> 00 03
device IDs = 3,4,5    -> 00 03 00 04 00 05
HTTP port  = 8000     -> 1F 40
file size  = 26472    -> 00 00 67 68
checksum   = 0xFAEA   -> FA EA
```

## 8. STM32 写应答

STM32 接受写命令后返回 Modbus 写多个寄存器应答。外层帧头为 `FE`，地址字段为 `03 00`。程序校验：

1. 整帧长度为 12 字节。
2. 外层累加和正确。
3. 从站地址为 `01`，功能码为 `10`。
4. 起始地址为 `0300`，寄存器数量为 `0030`。
5. Modbus CRC16 正确。

收到应答后发布 `COMMAND_ACKNOWLEDGED`。该状态只表示 STM32 已处理写请求，不表示固件下载完成。

## 9. 进度上报帧

### 9.1 固定布局

STM32 主动上报 `0x300`–`0x305`，整帧固定为 21 字节：

| 偏移 | 长度 | 字段 |
| ---: | ---: | --- |
| 0 | 1 | 帧头 `FD` |
| 1–2 | 2 | 起始寄存器 `03 00` |
| 3 | 1 | 从站地址 `01` |
| 4 | 1 | 功能码 `03` |
| 5 | 1 | 数据字节数 `0C` |
| 6–17 | 12 | 6 个大端寄存器 |
| 18–19 | 2 | Modbus CRC16，低字节在前 |
| 20 | 1 | 外层累加和 |

程序依次验证长度、帧头、起始地址、功能码、数据长度、外层累加和和 Modbus CRC。任一校验失败都丢弃该帧。

### 9.2 上报寄存器解释

| 寄存器 | 高 8 位 | 低 8 位 |
| --- | --- | --- |
| `0x300` | 当前设备地址；HTTP 阶段为 0 | 1 进行中；2 下载或校验失败 |
| `0x301` | 1 HTTP 下载；2 Y-Modem 传输 | 百分比 0–100 |

其余寄存器：

| 寄存器 | 含义 |
| --- | --- |
| `0x302` | 设备类型 |
| `0x303` | 固件 16 位累加和 |
| `0x304`–`0x305` | 固件长度，32 位大端 |

程序只接受类型、校验和、长度均与当前命令一致的进度帧。Y-Modem 阶段的设备地址还必须存在于当前目标地址列表中。

完整样例：

```text
FD 03 00 01 03 0C 01 01 02 64 00 0F 79 D1 00 01 1C 80 01 5C CB
```

解析结果：

```text
status         = 1，进行中
deviceAddress  = 1
stage          = 2，Y-Modem
percent        = 100
deviceType     = 15
checksum       = 0x79D1
fileSize       = 0x00011C80
```

## 10. 进度合并规则

- HTTP 阶段使用地址 0，更新整个文件的下载百分比。
- HTTP 百分比达到 98% 即认定下载完成并停止 HTTP 超时计时。
- 所有固件均在 HTTP 达到 98% 后发布 `TRANSFER_COMPLETED` 并释放升级占用。
- Y-Modem 上报不参与完成条件；HTTP 完成后本任务不再等待或处理后续 Y-Modem 状态。
- 从指令发出起超过 `upgrade_http_timeout_sec` 仍未达到 98%，发布 `FAILED` 并释放升级占用。
- Y-Modem 阶段按 `deviceAddress` 分别记录百分比。
- 同一设备、同一百分比的重复帧不会重复发布或重复计数。
- 某个地址首次出现 100% 后可加入 `completedIds`，但不影响 `upgrade_active_`。
- STM32 状态为 2 时立即发布 `FAILED`，失败前的百分比不再推进任务。

## 11. 完成语义和限制

`TRANSFER_COMPLETED` 只表示 STM32 的 HTTP 下载达到 98%，不等于已经验证：

- Flash 写入最终结果；
- MCU 已成功重启；
- 新固件版本已经生效；
- 设备功能已经恢复正常。

所有类型统一以 HTTP 98% 作为本次任务终点。后续 Y-Modem、Flash 写入、设备重启和版本切换不参与当前完成判断；如需最终确认，需要另行补充设备恢复通信和版本读取协议。

当前 task service 只在内存中缓存最近状态，进程重启后不会恢复历史升级任务，也不会自动重发写 Flash 指令。

## 12. 联调检查

1. 确认 RK3588 的 `upgrade_server_host`、`upgrade_http_port` 可被 STM32 访问。
2. 用浏览器或 `curl` 验证 `http://<host>:<port>/<fileName>` 能下载完整固件。
3. 启动话题观察命令，再提交 HTTP 请求。
4. 检查状态是否依次经过 `COMMAND_SENT`、`COMMAND_ACKNOWLEDGED`、下载和传输阶段。
5. 核对进度中的 `deviceType`、`deviceAddress`、`checksum` 和 `fileSize`。
6. HTTP 达到 98% 后接受 `TRANSFER_COMPLETED`；Y-Modem 状态只作观察。
7. 真机升级后人工核验设备重新上线、通信正常和版本正确。

