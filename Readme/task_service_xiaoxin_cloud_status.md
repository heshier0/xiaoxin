# task_service、xiaoxin 与云端的状态交互

运行范围：本页按 `tools/task_service/yanglao2025_task_20260129.py`、`robot_server/open_server.py` 和 `http_server_v2.py` 的当前代码描述。默认 HTTP 端口为 2333；实际端口和状态以目标机服务环境及 `/nav_state` 为准。日常导航定位当前由 AMCL 提供；任务结果协议与定位算法相互独立。

本文描述仓库代码中的任务与状态契约，覆盖 task_service（HTTP 4333）、xiaoxin `robot_server`（HTTP 2333）、状态落盘以及云端任务状态上报。

## 组件职责

- `task_service` 接收客户端任务、从 Java 接口获取任务点、按点调用 xiaoxin 导航，并把业务任务结果上报到云端。
- xiaoxin `robot_server` 是机器人运行与导航状态的权威来源，负责执行导航/返航、判定导航终态，并在 `ROBOT_STATE_DIR/navigation_task_result.json` 保存最近一次关联任务的结果。
- 云端任务状态由 `POST /system/updateTaskState` 更新。当前代码没有把 `/nav_state` 的完整快照持续上报到云端。

```mermaid
sequenceDiagram
    participant C as 云端 Java 服务
    participant T as task_service :4333
    participant X as xiaoxin robot_server :2333
    participant F as ROBOT_STATE_DIR 文件

    T->>C: POST /robot/setClientTask
    C-->>T: taskId、taskMxList、jsonFileName
    T->>X: GET /nav_state（任务前检查）
    T->>X: POST /navigate_to_pose（task_id、点位序号、attempt_id）
    X->>F: 写入 RUNNING 和任务关联信息
    loop 每 5 秒查询，最多 600 秒
        T->>X: GET /nav_state
        X-->>T: state、is_busy、nav_task_active、task_result
    end
    X->>F: 写入 SUCCEEDED、FAILED 或 CANCELED
    T->>C: POST /system/updateTaskState
    T->>X: POST /ack_task_result（attempt_id）
```

## xiaoxin 的机器人运行状态

`GET http://127.0.0.1:2333/nav_state` 是机器人到 task_service 的状态接口。task_service 接收完整 JSON，并在日志摘要中把 `current`（实时状态）与 `latest_task_result`（最近一次关联任务记录）分开。`state` 是当前运动/运行状态；`internal_state` 与 `task_state` 是服务器内部状态值，不能代替关联任务结果。

| 字段 | task_service 中的解释 |
|---|---|
| `state`、`is_busy`、`nav_task_active` | 当前是否处于导航、对桩、充电或空闲；`is_busy=false` 只表示当前不忙 |
| `docking_status`、`charge_signal_active` | 当前对桩阶段和实时充电信号；确认正在充电应同时核对充电信号 |
| `navigation.phase` | 当前导航执行阶段；`navigation.last_result` 是导航摘要，不是业务任务终态 |
| `task_result.task_kind`、`status` | 最近一次关联尝试的类型和结果，`NAVIGATION` 为点位，`RETURN_HOME` 为返航 |
| `task_result.task_point_index`、`task_point_name` | 点位序号和任务请求中的 `pointName`；返航时为空，旧记录可能缺少名称 |
| `task_result.reason_code`、`reason` | 未完成的具体原因；成功时为空 |
| `task_result.attempt_id`、`acknowledged` | 匹配本次尝试，以及 task_service 是否已处理结果；`acknowledged=true` 不表示任务成功 |

例如返航失败并停驶后，`state` 可以是 `IDLE`、`is_busy=false`，同时 `docking_status=FAILED` 且 `task_result={"task_kind":"RETURN_HOME","status":"FAILED","reason_code":"DOCK_ARUCO_SEARCH_TIMEOUT"}`。前者说明**此刻没有运动**，后者说明**最近一次返航未完成**；task_service 必须结合这些字段判断，不能把 `IDLE` 解释为任务成功。

| `state` | 含义 | `is_busy` 的通常值 |
|---|---|---:|
| `IDLE` | 空闲，等待任务 | `false` |
| `WAITING_NAV2` | 等待 Nav2 就绪 | `true` |
| `NAVIGATING` | 正在导航 | `true` |
| `DOCKING` | 正在充电桩对接 | `true` |
| `CHARGING` | 已确认充电 | `false` |
| `LEAVE_CHARGER` | 正在离开充电桩 | `true` |
| `CANCELLING` | 正在取消导航或任务 | `true` |
| `ERROR` | 定位、导航或其他运行错误 | `true` |

`is_busy` 的实现是：存在活动导航任务，或 `state` 不是 `IDLE`/`CHARGING`。因此 `ERROR` 可以同时表现为 `is_busy=true`；管理器允许在没有活动任务的情况下从 `ERROR` 提交重试，但 HTTP 入口仍会检查深度传感器和定位健康。`CHARGING` 可接收导航请求，机器人会先执行离桩流程。

`navigation` 子对象包含导航任务活动标记、执行阶段、最近 Nav2 结果和运动活动信息。`last_result` 是未关联业务任务的导航摘要；业务任务应使用 `task_result`，并按 `attempt_id` 匹配，不能只根据 `is_busy=false` 判断到达。

## 关联任务终态 `task_result`

导航开始前，xiaoxin 原子写入持久化记录；导航结束后写入终态。`task_result` 是最近一次关联任务记录，主要字段如下：

| 字段 | 含义 |
|---|---|
| `task_id` | 云端业务任务 ID |
| `task_point_index` / `task_point_name` | 请求中的点位序号和 `pointName`；返航时为空 |
| `attempt_id` | 每次导航/返航尝试的唯一 ID，用于避免旧结果冒充新结果 |
| `task_kind` | `NAVIGATION` 或 `RETURN_HOME` |
| `status` | `RUNNING`、`SUCCEEDED`、`FAILED`、`CANCELED`、`INTERRUPTED` |
| `reason_code` / `reason` | 终态原因；成功时为 `null` |
| `started_at` / `finished_at` | Unix 时间戳 |
| `acknowledged` | task_service 是否已处理并确认这条终态 |

例如：

```json
{
  "task_id": "49dac7eed68547c7a46ba1a83c01236d",
  "task_point_index": 2,
  "task_point_name": "tag_6",
  "attempt_id": "415ef831d705400b8270dd4f287a9f4a",
  "task_kind": "NAVIGATION",
  "status": "FAILED",
  "reason_code": "NAVIGATION_FAILED",
  "reason": "SINGLE task finished with result FAILED.",
  "acknowledged": false
}
```

导航点失败可能仍是通用 `NAVIGATION_FAILED`；返航失败会按阶段记录原因，例如 `RETURN_HOME_NAVIGATION_FAILED`、`DOCK_ARUCO_SEARCH_TIMEOUT`、`DOCKING_FAILED` 或 `DOCKING_TIMEOUT`。这些原因来自机器人状态机；轮子打滑等硬件根因仍需结合运动、定位和运行日志判断。

如果 xiaoxin 重启时落盘结果仍为 `RUNNING`，启动时会改记为 `INTERRUPTED`、`PROCESS_RESTARTED`，并保留为未确认结果。断电期间机器人无法即时上报，重启后才能发现并补报。
该文件保存最近一次任务结果，以及被后续指令替换但尚未确认的终态。后者通过 `/nav_state.pending_task_results` 暴露，供 task_service 持续补报。是否接收新指令以机器人当前状态和活动任务为准，未确认结果不会阻止空闲机器人返航或接收下一条指令。

`POST /ack_task_result` 请求体为 `{"attempt_id":"..."}`。匹配当前或待补报结果后返回 200：当前结果标为已确认，历史待补报结果从列表移除；缺少 ID 返回 400，结果不匹配返回 404。

## task_service 的处理规则

任务点导航请求携带 `task_id`、`task_point_index`、请求中的 `task_point_name`、`attempt_id` 和 `task_kind=NAVIGATION`。task_service 每 5 秒查询 `/nav_state`，等待与本次 `attempt_id` 相同的终态，最长 600 秒；到达必须以匹配到的 `SUCCEEDED` 为准。

- `SUCCEEDED`：先将点位序号和请求中的 `pointName` 作为执行中进度上报，再确认 xiaoxin 结果，随后执行该点动作。云端上报异常、超时或返回失败只记录日志，仍确认本地导航结果并继续当前点动作和后续点位；正常调度中上报失败的该点进度不会保留给恢复流程补报。
- 点位没有 `exeAction` 时默认只要求到达 XY；有动作时要求目标朝向。云端点位可用 `requireGoalYaw: true/false` 显式覆盖。
- 仅当点位显式设置 `allowSkip: true` 且导航结果为 `FAILED` 时，确认该点失败并继续后续点位；取消不会跳过。返航成功后如有跳过点，整单以 `PARTIAL_INSPECTION` 和失败状态 4 上报，不能报为全部成功。
- `FAILED` / `INTERRUPTED`：上报失败并停止后续点位。
- `CANCELED`：按取消状态处理并确认结果。
- 等待超时：请求取消导航，再上报 `NAVIGATION_TIMEOUT`；如果取消终态可取回，也会确认它。

任务点全部到达后，task_service 以同一个 `task_id`、新的 `attempt_id` 启动 `RETURN_HOME`；确认充电后才上报最终成功（2）。返航失败、超时或缺少回航点时上报失败（4），并带失败原因。没有 `task_id` 的低电量自动返航不等待云端任务状态确认。

task_service 启动后会检查 xiaoxin 留下的结果；结果已确认时直接结束，未确认时最多重试 24 次、每次间隔 5 秒。若 task_service 自身重启而 xiaoxin 仍在运行，线程会等待当前结果成为终态后再补报；超过约 120 秒仍未完成则停止本轮重试，结果会继续保留在 xiaoxin 端。

任务前置检查允许 `IDLE`、`CHARGING`、`ERROR` 且 `nav_task_active=false` 的状态；若发现未确认的旧终态，会先尝试补报和确认。真正下发时，xiaoxin 还会独立执行深度传感器和定位健康检查，未通过时返回错误/409。

## 云端任务状态与上报

`task_service` 把 `POST /exeRobotTask` 的客户端请求转发到云端 `POST /robot/setClientTask`。执行需要云端返回非空 `data`，其中包含 `taskId`、`taskMxList` 和可选的 `jsonFileName`。如果返回 `data={}`，当前实现会记录“任务信息不存在”并直接结束请求，不会在本地按 `taskTime` 排程。

执行状态通过 `POST /system/updateTaskState` 上报，请求超时设为 5 秒：

| `taskStatus` | 当前代码含义 |
|---:|---|
| `1` | 任务开始执行，或某个点位导航成功后的进度 |
| `2` | 所有点位完成且返航充电成功 |
| `3` | 任务取消或中断 |
| `4` | 点位导航或返航失败、超时 |

请求体基础字段为 `taskId`、`taskStatus`。到达点位或点位失败时，附带 `taskPointIndex`、`pointName`；失败时附带 `failureCode`、`failureReason`。点位名直接取自收到的 `taskMxList[].pointName`，并存入 xiaoxin 的关联任务结果，以便重启后补报。task_service 同时检查 HTTP 状态和响应体的 `code`/`success`。

**本阶段只确认机器人到 task_service 的 `/nav_state` 字段；云端字段合同留待下一阶段确认。** 仓库里没有云端接口契约。 `taskStatus=4`、`pointName`、`failureCode` 和 `failureReason` 是否被云端持久化并展示，需用云端接口实现或实际记录验证；HTTP 成功响应只能证明请求被接收。

机器人实时 `state`、`is_busy`、定位和运动快照目前由 task_service 本地查询并写入日志；此路径没有把每次 `/nav_state` 快照持续推送到云端。云端任务状态不是机器人实时状态的替代品。

MQTT 另订阅 `{robot_id}_task`、`{robot_id}_voice`、`{robot_id}_log`。任务主题消息必须包含 `taskMxList` 才会进入导航调度器。订阅使用 Paho 默认 QoS 0；连接中断期间的消息没有本地持久队列保障。`taskTime` 由客户端请求转给 Java，task_service 本身不解释时间并触发任务。

其他云端接口（照片、巡检照片、地图、日志、尿湿信息）传输的是对应业务数据，不是机器人运行状态；电池监控在此服务中主要更新本地 `robot.json`。

## 日志位置与排查

- task_service 日志：`/home/user/robot_log/tauri_ros_service_YYYYMMDD.log`。每次导航状态查询会写入 `nav_state is {...}`，并分开记录 `current` 与 `latest_task_result`；任务终态 JSON 中包含 `task_id`、`attempt_id`、点位与失败原因。
- xiaoxin 导航服务日志：systemd journal，以及 `/home/user/ros_log/log_server_*.log`、`log_nav_*.log` 等运行日志。
- 机器人状态不是固定周期心跳。空闲且没有任务时，日志不会持续刷新状态；有任务查询、启动恢复查询或其他状态请求时才会记录。

排查某次任务时，先按 `task_id`/`attempt_id` 查 task_service 日志，再对照同一时间的 `/nav_state.task_result`、xiaoxin server 日志和云端 `updateTaskState` 返回。`navigation.last_result` 若不带同一 `attempt_id`，不能作为该业务任务的最终结论。
