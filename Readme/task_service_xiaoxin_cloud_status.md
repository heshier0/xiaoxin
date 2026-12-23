# task_service、xiaoxin 与云端的状态交互

运行范围：本页按 `tools/task_service/yanglao2025_task_20260129.py`、`robot_server/open_server.py` 和 `http_server.py` 的当前代码描述。默认 HTTP 端口为 2333；实际端口和状态以目标机服务环境及 `/nav_state` 为准。日常导航定位当前由 AMCL 提供；任务结果协议与定位算法相互独立。

本文描述仓库代码中的任务与状态契约，覆盖 task_service（HTTP 4333）、xiaoxin `robot_server`（HTTP 2333）、状态落盘以及云端任务状态上报。

## 需求来源与实现默认值

本文必须区分三类内容，旧代码和历史文档本身不产生新的业务授权。

| 类型 | 已确认内容或来源 |
|---|---|
| 用户确认的业务约定 | 云端 0 未执行、1 执行中、2 全部巡检完成且成功回桩充电、3 未成功回桩的停驶/超时、4 巡检未完成但成功回桩充电、5 人工取消或急停；进程中断不报4 |
| 用户确认的功能选择 | 取消补访；保留找码失败后的激光回退；保留接触失败后的前移重新找码。相关确认与变更记录见 `analysis/restore_laser_20261120/恢复范围.md` |
| 用户确认的拒收处理 | Nav2 明确拒收普通可选巡检目标时，记录未完成并继续后续点；拒收不等于无路。通信超时、空响应和服务不可用仍走原数据故障处理；保留关键点、取消及既有失败上限 |
| 用户确认的到达容差 | 2026-11-21：云端单点与手动队列统一采用最终位置误差不超过0.25米、最终朝向误差不超过0.12rad；原有是否要求朝向的规则保持，实际生效以部署版本及环境覆盖为准 |
| 用户确认的外扩与预测统一 | 2026-11-23：外扩从0.055m减少0.03m至0.025m，规划、碰撞和恢复同步；转向出口与恢复共用预测公式，完整转弧与速度预测取并集，不再重复加固定转角。原速度、预算、实体轮廓和硬件保护保留；Nav2普通位置到达同步已确认的0.25m |
| 用户确认的后退与搜索 | 2026-11-23最新要求覆盖R16：受困后先后退0.10m并左右探寻，无出路再后退0.10m并左右探寻；两轮均无出路后按原约定尝试下一点或返航，不追加第三轮。移除历史直行轨迹限距和同位置一次后退锁；两轮保持原始零位、左探→归零→右探。硬件、数据、实时实测障碍和取消保护保留，归零失败不强转。下一目标或新任务重建两轮预算，地图修正不重置当前轮次。R17已在真实返桩充电后部署，部署不代替脱困运动验收 |
| 用户确认的脱离优先 | 2026-11-21：允许本点未完成时安全脱离，末端脱困成功且已离开本点位置范围时，记录未完成并继续，不主动驱回原点精修；末端位置/朝向验收失败不应单凭偏离目标升级为整机无法运动；可选点按原allowSkip规则继续后续点或返航，失败点不执行动作。动作未结束、数据故障与急停保留保护；行进方向受阻的后续调度以2026-11-23确认规则为准 |
| 用户再次确认的跳点策略 | 2026-11-23：tag4到不了应尝试下一点；普通巡检的LOCAL_MOTION_BLOCKED只说明当前方向的恢复未成功，不能直接停止剩余巡检。确认旧动作结束与数据健康后按allowSkip尝试下一目标；安全出口、急停、系统/数据故障、关键点及队列连续失败上限保留。返航本身受阻的等待规则不变 |
| 用户确认的修改边界 | 关闭、替换其它流程或改变既有接口/策略而产生冲突时，须先说明具体影响并征得同意；只保留 V2 导航，可移除旧恢复分支，但保留建图、地图编辑、充电和对外接口 |
| 现场证据 | 各版本、任务入口、扫描/里程计及充电记录；只证明对应场景，不把一次成功或软件通过数视为所有场景通过 |
| 实现默认值 | 下表记录当前代码选值，不能说成用户提出的业务要求；本次整理保持这些值不变 |

| 当前实现默认 | 生效范围 | 来源 |
|---|---|---|
| 600秒 | 独立返航默认总预算，可由请求 `max_duration_sec` 指定；队列巡检结束后新建自动返航预算，不是巡检队列总时限 | `navigation_task_manager.DEFAULT_RETURN_HOME_DURATION_SEC`；HTTP/业务调度入口保留现有请求处理 |
| 最多六步、45秒 | 增量脱困的局部上限，同时受父期限、取消及每步安全检查约束；不是必然执行六步或保证脱困 | `INCREMENTAL_EXIT_MAX_STEPS`、`INCREMENTAL_EXIT_DURATION_SEC` |
| 左右各最多90度、单步0.18rad | 2026-11-23：受阻进入位置后先左转探路、回到进入朝向、再右转探路，结束后仍回到进入朝向。单步取在线预测下限，扫掠不安全则停在该侧；归零失败不再探另一侧。不是保证一定能转满或驶离 | `SIDE_PROBE_LIMIT`、`SIDE_PROBE_STEP` |
| 每段0.10米、最多两轮 | 固定距离受控后退，速度0.04m/s，不按历史走廊扣距离；每轮后左右探寻，只有真实距离达标才报完成，保护触发可中止 | `recent_retrace.MAX_BACKUP_DISTANCE`、`BACKUP_SPEED`、`_backup_then_side_probe`及最终出口独立保护 |
| 队列继续策略与上限 | `queue_continue_on_segment_failure` 缺省 true、连续失败上限缺省2，仍受关键点与执行/数据故障保护；这是当前界面队列的实现默认，与业务层逐点策略区分，本轮不擅自改上限 | `ROBOT_QUEUE_CONTINUE_ON_SEGMENT_FAILURE`、`ROBOT_QUEUE_MAX_CONSECUTIVE_FAILURES` |
| `allowSkip` 缺省为 true | 业务调度中已分类的目标级失败可跳过；执行/数据链故障不能据此连跳后续点 | `should_skip_failed_point` |
| 无点位动作时默认只要求 XY | 有动作默认要求朝向，可用原 `requireGoalYaw` 字段覆盖 | `point_requires_goal_yaw` |
| 正常启动按已知桩位处理 | 桩外维护必须显式使用现有维护流程并核验定位；未知实物位置向用户核对 | `ROBOT_STARTUP_AT_DOCK` 与启动文档 |
| V2 不强制要求深度链就绪 | 当前 `require_depth_obstacles=False`；不能据此推断所有深度输入都已关闭，仍需核对具体启动配置 | `NavigationServer.__init__`，本轮未变动 |
| V2 不做点后主动重定位/点位锚定/轮速修正地图 | 持续 AMCL 仍工作；`post_goal_self_localization_enabled`、`queue_segment_anchor_enabled`、`queue_odom_map_fusion_enabled` 当前为 false | `NavigationServer.__init__`，现有实现选择，不是本轮新增业务约定 |

需要改变实现默认值或恢复顺序时，先给出触发场景、拟改行为和影响范围；与上述业务约定或其它流程冲突时先取得用户同意，不用文档给自己的假设背书。

## 组件职责

- `task_service` 接收客户端任务、从 Java 接口获取任务点、按点调用 xiaoxin 导航，并把业务任务结果上报到云端。
- `robot_server` 的 HTTP 层负责校验请求并交给 `NavigationTaskManager`；任务管理器拥有线程、预算、失败原因与终态，服务器提供 ROS 对象、配置及定位服务，并在 `ROBOT_STATE_DIR/navigation_task_result.json` 保存最近一次关联任务的结果。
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
| `docking_status`、`charge_signal_active` | 当前对桩阶段和最近保存的充电信号值；本次回桩成功还需关联对桩与充电接触证据 |
| `charge_signal_age_sec` | 最近有效充电事件距今的秒数；尚未收到事件时为空。历史锁存值不能单独证明本次已回桩 |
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
| `departure` | 本次离桩记录：执行中、完成、未完成、拒绝或无需执行；包含中文说明及已采集的里程计位移。无需执行不等于本次实测完成离桩 |
| `last_motion_failure` / `failure_summary` | 本次此前最近动作异常及终态中文说明，保留实测位移、转角和本次安全采样输出；用于解释现象，不代替失败码或认定硬件根因 |
| `motion_feedback_warnings` | 本次按 `vx`、`wz` 分别保留最近的持续速度偏差告警，包含输出、实测值、单位、持续时间、反馈年龄和采样时间；task_service 会打印新增或更新的告警 |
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

音量按机器人系统本地时间设置 PCM：08:00（含）至17:00（不含）为85%，其余时间为60%。服务启动时应用一次，之后每个整点检查并校正为当前目标值；这是 `amixer` 的 PCM 百分比，不是 UI 音量刻度。

任务点导航请求携带 `task_id`、`task_point_index`、请求中的 `task_point_name`、`attempt_id` 和 `task_kind=NAVIGATION`。task_service 每 5 秒查询 `/nav_state`，等待与本次 `attempt_id` 相同的终态，最长 600 秒；到达必须以匹配到的 `SUCCEEDED` 为准。

- `SUCCEEDED`：记录点位进度、确认结果，再执行点位动作。云端上报和 ACK 暂时失败不会结束巡检；待处理状态保存在 `/home/user/navigation_dispatch.sqlite3`。
- 周期抓拍用于记录整轮导航，短暂停车、数据等待、避障恢复、跳至下一点和原任务内的返航继续抓拍。返航恢复确认失败、匹配本次尝试且已确认停稳后可提前停拍，本轮调度正式收尾时停止其余周期抓拍。点位动作仍由该点的 `SUCCEEDED` 触发。
- 点位没有 `exeAction` 时默认只要求到达 XY；有动作时要求目标朝向。`requireGoalYaw: true/false` 可显式覆盖。
- `PERSISTENT_OBSTACLE`、`GOAL_UNREACHABLE`：`allowSkip: true` 或未配置时，记录未完成并继续后续点；不补访。`allowSkip: false` 表示提前返航。未完成点不执行动作，成功回桩后任务上报 4。
- `NAV2_DATA_UNAVAILABLE`、`NAV2_SYSTEM_ERROR`、旧 `RECOVERY_EXHAUSTED`、规划/清图超时及精修暂时失败等先重试当前点。调度器确认旧动作结束，等待 `/nav_state.navigation.continuation.ready` 连续两次为 true 后，使用新 `attempt_id` 重试。同一任务同一点最多尝试三次（含首次）；三次仍失败则记录 `POINT_RETRY_EXHAUSTED`。停止剩余巡检并进入安全返航等待，不把系统故障耗尽次数当作目标无路跳点。每轮健康等待最多 60 秒；取消、急停、低电量返航请求及任务被接管可提前结束等待。未知故障保持保护停车。
- `NAV2_GOAL_REJECTED`：动作服务器已经返回明确拒收；按用户确认记录该普通可选点未完成并继续后续，不声称目标无路、不执行失败点动作。动作服务器不可用、响应超时或空响应不得归入此类，仍保留数据恢复/保护；直接队列沿用既有关键点和连续失败上限。
- `GOAL_HEADING_BLOCKED`：数据健康、位置已在容差内，但本点最终朝向受阻。按原 `allowSkip` 规则跳过本点并继续后续点，不执行失败点动作、不加入补访；后续点走原有 Nav2 规划与安全链。`allowSkip: false` 仍提前返航；后续普通点的 `LOCAL_MOTION_BLOCKED` 按下条处理，系统/数据故障仍按原规则停止或有限重试。
- `GOAL_POSE_BLOCKED`：已进入末端复验，旧动作确认结束且导航数据健康，但恢复后位置仍未满足容差；只说明当前点未完成。按原`allowSkip`规则继续后续点，不执行失败点动作、不补访；下一点重新经过原Nav2规划与安全链。末端超时或无进展同样按实际位置归入目标级失败；已有执行/数据故障不改写为此类。
- `LOCAL_MOTION_BLOCKED`：普通巡检按当前目标方向执行受阻处理；不表示所有目标都无法执行。业务层确认旧动作结束与数据健康后，按allowSkip记录当前点未完成并尝试下一点；手动队列增加同样的交接检查，保留关键点、开关与连续失败上限。每个新目标重新走原Nav2和安全链，不执行失败点动作、不补访；急停、未知故障、系统/数据故障不得据此跳点。返航若同样受阻，仍沿用有限返航与障碍变化等待，不反向恢复巡检。
- 健康门控同时检查扫描、里程计、定位、命令与实际静止状态，以及控制器自身 TF/地图状态和两张代价地图的实际更新状态；仅原始扫描或地图消息时间戳新鲜不算恢复。旧动作无法确认结束时不能下发新动作。
- 单点和队列的末端朝向持续受阻时，先确认旧动作结束，检查两向转弧及受保护的短转、短进；所有动作重新验证扫描、真实里程计和父级预算。XY 精修失败先确认旧动作结束并重新测量位置；位置已满足时继续验证目标朝向，否则在原精修剩余时间内复用分级恢复。精修失败不再直接触发跳点，取消结果不能改报普通失败。
- 仅在导航数据有效且确认为障碍或无路时，首次恢复尝试受保护的顺时针整圈探测，分四段 90°、逐段等待新扫描并验证实际转角；约 200° 雷达不能证明全向扫掠安全时仍跳过旋转，不启用倒退或碰撞旁路。系统和数据故障先等待恢复，不触发旋转探测。
- 巡检和返航共用 `TASK_DISPATCH_LOCK`；低电量线程只提出提前返航请求，不再通过全局取消抢占动作。出发前固定并检查本轮地图和桩位，缺失时不出发。
- 机器人端独立返航与队列自动返航共用本轮预算初始化和退出清理：独立返航沿用调用方预算（包含离桩耗时），队列在巡检结束后新建 600 秒返航预算，不继承旧任务期限或失败原因；队列终态保留本轮具体返航错误。视觉对桩仍在桩前阶段完成后独立计时，并受本轮总期限约束。
- 末端倒车完成并停稳后，即使未确认充电，也尝试恢复当前地图的充电桩初始位姿。视觉对桩在最后一次爬行达到行程上限后，通过原停车服务应答 `REVERSE_COMPLETED` 标记完成；激光回退按实测里程达到行程上限判断。未完成倒车、取消、提前打滑或里程计丢失不触发无接触重置。未确认充电时，须核对同地图的已确认桩位扫描、里程计和停稳状态，AMCL 收敛并经新扫描复核后才允许后续任务按原安全流程离桩。校验失败保留定位保护。定位恢复不写入充电成功，不覆盖充电参照，返航失败仍按原约定上报。
- 机器人端恢复旧版对桩流程，180 秒从桩前导航和朝向调整完成后开始；接触失败按原有 max_retries 预算前移、转回找标后重新对桩；找标失败保留原有激光回退充电流程，整个流程受本轮返航总预算约束；失败退出不回写倒车前旧定位。task_service 每个任务的返航总共最多三次、总时长最多 15 分钟，计数和起始时间保存在检查点中，服务恢复不会重置预算。预算内的已知暂时失败可进入 `WAITING_HOME`，30 秒后由后台线程再次评估；预算耗尽后进入 `PROTECTED` 并报告 `RETURN_HOME_RETRY_EXHAUSTED`，不再无限重试。持续不健康、急停或未知故障不会获准运动。人工取消优先退出；已确认充电时不再离桩重复返航。
- 对桩超时、对桩运行失败、对桩定位暂不可用、控制服务不可用和取消未确认会保留返航等待；下一次尝试必须重新通过动作结束与健康门控。启动校验拒绝 `DOCKING_START_FAILED`、离桩失败 `LEAVE_CHARGER_FAILED` 保留保护，不通过重试绕过校准或硬件约束。桩前导航交接超时不能再按“已空闲”进入直接对齐。
- task_service 保存整轮检查点。服务重启后核对遗留动作，健康允许时提前返航，不重放可能已执行过的拍照等点位动作。新任务已接管、人工取消或急停时不自动接管旧任务。机器人服务自身仍将重启前的 `RUNNING` 记为 `INTERRUPTED/PROCESS_RESTARTED`。
- 升级后重启调度服务时，对旧 `PROTECTED` 检查点仅在任务编号与机器人失败结果匹配、错误码现已明确为可恢复时重新评估返航；未知故障保持保护。恢复前仍经过实时健康门控，不能重放旧点位动作或接管别人的任务。

所有巡检点已处理后，task_service 以相同 `task_id`、新的 `attempt_id` 启动 `RETURN_HOME`。真实充电成功后，有未完成点时上报 `PARTIAL_INSPECTION` / 状态 4，全部完成才上报状态 2。返航等待或失败不能报为充电成功。

2026-11-19 用户确认：巡检途中或返航受阻、失败停驶且尚未成功回桩，云端统一显示状态 3「超时」，即使本地仍保留 `WAITING_HOME` 检查点。后续返航请求实际被接收时再上报状态 1；成功回桩后按巡检是否完整上报状态 2 或 4。人工取消、急停按钮按下，以及前后防撞条触发导致的导航任务终止，均上报状态 5「已删除」；进程中断且未确认回桩成功上报状态 3。状态 4 仅用于巡检未完成但已成功回桩。2026-11-26 用户确认：定位已被标为不可信后，导航和返航请求直接拒绝，不因 AMCL 标准差变小而重新放行；该拒绝上报状态 5「已删除」，不进入自动重试。启动阶段尚未完成首次收敛仍按未就绪处理，可上报状态 3。

SQLite 还保存已经由调度器消费但 ACK 尚未成功的尝试。后台对它们仅重试 ACK，避免旧点位结果覆盖整轮终态。云端上报按任务保存最新待发送状态，终态会替换旧进度；后台持续重试。数据库不保存完整巡检历史。磁盘或数据库不可写时不能保证重启恢复，应检查服务日志。

此变更需同步编译部署 `nav2_controller`（含地图健康插件）、`nav2_regulated_pure_pursuit_controller`，并同步 `robot_server`、Nav2 参数与启动文件、实际运行的 task_service 脚本。缺少新的控制器或地图健康状态时，门控保持不可用。实施和证据见 [2026-10-22 修复记录](navigation_data_recovery_revisit_20261022.md)。

## 云端任务状态与上报

`task_service` 把 `POST /exeRobotTask` 的客户端请求转发到云端 `POST /robot/setClientTask`。执行需要云端返回非空 `data`，其中包含 `taskId`、`taskMxList` 和可选的 `jsonFileName`。如果返回 `data={}`，当前实现会记录“任务信息不存在”并直接结束请求，不会在本地按 `taskTime` 排程。

执行状态通过 `POST /system/updateTaskState` 上报，请求超时设为 5 秒：

| `taskStatus` | 云端显示与上报含义 |
|---:|---|
| `0` | 未执行；调度器不将已经开始的任务退回此状态 |
| `1` | 执行中；任务开始、点位进度或实际接收返航请求 |
| `2` | 所有点位完成且返航充电成功 |
| `3` | 超时；巡检或返航途中失败停驶且尚未成功回桩，或前置检查等待超时 |
| `4` | 中断；仅巡检未完成但已成功回桩 |
| `5` | 已删除；人工取消、急停按钮、前后防撞条触发，以及定位不可信后拒绝的导航或返航请求，均上报此值 |

请求体基础字段为 `taskId`、`taskStatus`。到达点位或点位失败时，附带 `taskPointIndex`、`pointName`；失败时附带 `failureCode`、`failureReason`。点位名直接取自收到的 `taskMxList[].pointName`，并存入 xiaoxin 的关联任务结果，以便重启后补报。task_service 同时检查 HTTP 状态和响应体的 `code`/`success`。

上述状态码与显示名称以用户于 2026-11-19 明确提供的云端契约为准。`pointName`、`failureCode` 和 `failureReason` 是否被云端持久化并展示，仍需用云端接口实现或实际记录验证；HTTP 成功响应只能证明请求被接收。

机器人实时 `state`、`is_busy`、定位和运动快照目前由 task_service 本地查询并写入日志；此路径没有把每次 `/nav_state` 快照持续推送到云端。云端任务状态不是机器人实时状态的替代品。

MQTT 另订阅 `{robot_id}_task`、`{robot_id}_voice`、`{robot_id}_log`。任务主题消息必须包含 `taskMxList` 才会进入导航调度器。三个主题的订阅 QoS 为 2。云端若仍按 QoS 0 发布，实际投递仍是 QoS 0，连接中断期间的消息没有本地持久队列保障。`taskTime` 由客户端请求转给 Java，task_service 本身不解释时间并触发任务。

其他云端接口（照片、巡检照片、地图、日志、尿湿信息）传输的是对应业务数据，不是机器人运行状态；电池监控在此服务中主要更新本地 `robot.json`。

## 日志位置与排查

2026-11-28 日志增强（已随2026-11-30 R18部署）：xiaoxin 日志在关键事件前新增 `导航说明 task=... point=... attempt=...`，直接写明离桩结果、实测运动和失败上下文；原 `NAV_EVENT` JSON 保留。task_service 在原状态摘要前输出同一任务的中文说明，并保留 `departure`、`last_motion_failure` 和 `failure_summary`，按变化或60秒输出。充电事件年龄只用于展示，不改变充电判定或调度策略。历史日志不会补写；11月27日23:46一轮的还原及证据见 `analysis/navigation_status_20261127_2346/README.md`。

2026-11-30 补充速度反馈告警：最终 `/cmd_vel` 有输出、同一分量 `/odom` 实测接近0并持续2秒时，在 xiaoxin 日志以 WARNING 输出中文说明及 `NAV_EVENT motion_feedback_mismatch`。当前日志实现默认：线速度输出绝对值至少0.01m/s、实测不超过0.003m/s；角速度输出绝对值至少0.03rad/s、实测不超过0.01rad/s。里程计接收年龄不超过0.5秒，连续命令间隔不超过0.5秒；反馈缺失、过期、非有限值、输出停止或恢复运动时重新计时。同分量每10秒重复一次，正反向均按绝对值判断。未关联任务的运动也会写机器人日志；活动任务按分量保留告警，task_service 打印新增或更新项，终态仍保留证据。以上均为日志判据，不改变导航、充电、停车、重试和任务失败分类；已随 R18 部署。

R18 部署核验：`xiaoxin-nav-20261130-feedback-logging-r18` 已通过 `colcon build --merge-install` 实体构建和完整安装切换，2800个安装文件核对、无符号链接或egg-link；实际task_service脚本同步重启，HTTP 2333/4333与导航数据链就绪。等待本轮真实返航充电后才切换；重启后尚无新的充电事件（`charge_signal_active=null`），维持原桩位启动保护。部署后被动采集5秒里程计101个样本，位移和最大线/角速度均为0；未主动发起运动验收。记录见 `analysis/navigation_feedback_deploy_20261130/README.md`。

- 电池状态在首次收到数据时及此后每 20 分钟打印一次，包含 SOC、电压、电流、充电状态和采样时间；尚未收到数据时打印提示。原有电压变化日志保留。
- 充电信号接通/断开、急停按钮按下/解除、前后防撞条触发/恢复按各自状态变化立即打印；重复状态不刷屏，急停和防撞条触发使用 WARNING。
- task_service 日志：`/home/user/robot_log/tauri_ros_service_YYYYMMDD.log`。状态摘要按变化或60秒输出，分开记录 `current` 与 `latest_task_result`；任务终态 JSON 中包含 `task_id`、`attempt_id`、点位与失败原因。
- xiaoxin 导航服务日志：`/home/user/robot_log/xiaoxin_YYYYMMDD.log`，必要时补查 systemd journal。
- 机器人状态不是固定周期心跳。空闲且没有任务时，日志不会持续刷新状态；有任务查询、启动恢复查询或其他状态请求时才会记录。

排查某次任务时，先按 `task_id`/`attempt_id` 查 task_service 日志，再对照同一时间的 `/nav_state.task_result`、xiaoxin server 日志和云端 `updateTaskState` 返回。`navigation.last_result` 若不带同一 `attempt_id`，不能作为该业务任务的最终结论。

## 2026-11-21 单一服务与统一任务生命周期

当前源码已将 AMCL 的 V2 实现并入 `http_server.NavigationServer`，`open_server` 仅实例化此类，删除 `http_server_v2.py` 及继承覆盖关系。原14个覆盖方法按实际生效的 V2 行为收敛；45个已无生产调用者的旧定位/恢复辅助方法退役。保留 Cartographer 建图与地图操作，HTTP 路由和建图、更新、保存、切图处理函数的 AST 与整理前一致。保留的 AMCL 方法体另行逐个比较；离桩校验只是从继承覆盖改为显式调用。

各导航入口共用以下阶段，不允许接口层直接运行任务线程或下发 Nav2 运动：

| 阶段 | 唯一执行位置 | 入口关系 |
|---|---|---|
| 接单、重复尝试和占用校验 | `NavigationTaskManager._claim_task` | 单点、界面队列、独立返航均检查；直接内部调用也不能绕过忙状态 |
| 工作线程启动 | `_start_task` | 三种入口共用；线程构造/启动失败完成失败记录并释放占用 |
| 离桩 | `_ensure_undocked` | 三种入口共用；定位服务仅提供桩位校验，管理器执行原有受保护前移 |
| Nav2 等待与恢复 | `_wait_navigation_with_recovery` | 复用现有健康、取消、旧动作交接及脱困链 |
| 返航与充电 | `_complete_go_home_docking` | 独立返航与队列自动返航共用，保留各自已有预算起点 |
| 终态与释放 | `_finish_task` | 三种入口共用，取消优先；录包收尾异常也释放任务标记与本轮预算 |

接口层负责参数、请求关联和 HTTP 响应；业务层负责巡检点动作、未完成点记录及云端状态；管理器负责运动任务阶段和恢复；`BasicNavigator` 负责 ROS Action 句柄与取消确认。定位、扫描和 ROS 服务适配仍由 `NavigationServer` 承载，不将它误称为只含 HTTP 的类。服务类不再直接发起或取消 Nav2 运动，也不反向调用管理器执行点位运动复验。

原附加0.8米离桩函数没有生产调用条件：任务占用已建立时，状态解析优先返回 `NAVIGATING`，之后的 `was_charging` 判断不会成立。本轮删除该遗留函数和分支，保留实际使用的距离确认离桩。未新增补访、恢复层、依赖或配置项；离桩距离、避障、脱困、找码、激光回退和接触重试参数不变。

本轮软件回归854项通过（94.64秒）；删除上述无效分支后，相关任务/离桩测试组218项复验通过（16.63秒）。测试数量变化包含旧定位路径测试退役及当前 AMCL、线程启动、忙状态和异常收尾覆盖补充，不能与上一轮892项直接比较覆盖强弱。保留建图保存、切图、旧地图回调隔离等检查。三项规范检查及实际运动闭环仍未验收。

部署结果：`xiaoxin-nav-20261121-unified-r9` 已切换至机器人实体 `install/`。两个 Python 包通过 `colcon build --merge-install` 构建；3575个安装文件的清单核验通过，运行代码差异限定为服务合并、任务管理器、启动入口和 Nav2 适配器，另同步业务脚本的拒收分类。与实机基线相比，`slam_control` 运行模块、参数和行为树均未变化；地图哈希保持一致。源码、安装与桌面实际业务脚本逐文件对应，旧 V2 文件在运行源码与安装中均不存在。`xiaoxin.service` active、HTTP 2333/4333 就绪、业务调度已恢复；桩位启动定位可信，Nav2 消费链就绪。用户确认机器人在桩上，重启后充电信号尚无新事件时仍使用原桩位离桩锁存，不据此改动充电链。

部署后只读采集5秒实际 `/odom`：85个样本、净位移0米、最大线速度0、最大角速度约0.000149 rad/s。加载路径均位于 `/home/user/robot_xiaoxin_ws/install/`；删除临时构建区后，新进程导入及导航就绪再次通过。未下发运动任务，不能将这些静止检查算作导航、脱困或充电闭环通过。构建、前后清单、部署结果、启动状态和里程计摘要集中在机器人 `releases/navigation_consolidation_20261121_r9/`；该目录保留一份切换前安装与相关源文件用于回退，未删除旧历史发布备份。机器人本轮临时构建、上传包和切换脚本共4,576,150字节已清理。本地另清理81个可再生缓存文件，共1,643,868字节，并删除本轮 `/tmp` 下源码对照、测试日志和一次性脚本。架构边界检查已纳入现有回归，相关11项检查通过，防止重新引入继承版本入口及服务层直接运动调用。

## 2026-11-21 整理边界与归档

本轮按用户确认只保留 V2 导航，删除旧队列轮询恢复及十个专用辅助方法；保留建图、地图编辑、充电、激光回退和对外 HTTP/ROS 接口。HTTP 层不再保留35个同名运动转发，任务管理器不再用 `__getattr__` 读取服务器：ROS/定位/配置依赖显式从 `server` 访问，任务预算和失败原因只属于管理器。共享 V2 等待保留原停滞诊断及原录包总开关。

到达复验失败以前会无记录进入下一点，现按已有单点尝试次数重试当前点；仍失败按原跳点/停止规则记录，防止未完成点漏报。单点与队列的真实容差、稳定时间差异保持，不为了合并代码擅自改值。

用户已同意将十二个本轮排障目录归档。原始日志、调试脚本和源码快照见 `analysis/archives/navigation_diagnostics_20261119_20261120.tar.gz`，逐文件大小及 SHA-256 在同名 `.manifest.json` 中。原路径重放前需先解包，例如在工作区根目录执行：

```bash
tar -xzf analysis/archives/navigation_diagnostics_20261119_20261120.tar.gz -C . analysis/retrace_priority_20261120/acceptance_queue/navigation.log
```

报告和结果摘要仍在原位置，`src/navigation/robot_server/test/fixtures/` 中的回归样本保留；历史大型现场目录、驱动SDK、模型、现有 `install/` 和实机发布备份不在本轮删除范围。

本轮归档121个文件，原始总计82,157,971字节，压缩后11,266,454字节；逐文件校验大小及SHA-256通过。另清理 `tools/build/upper_object_locator` 中150,043,728字节的可再生打包产物，保留 `tools/upper_object_locator.py` 源码。未新增生产模块、依赖或配置项，未改动HTTP路由和保留配置项的默认值。大文件中仍有现存复杂逻辑；本轮只整理已核对调用者和行为的范围，不声称消除了整个项目的所有问题。

第一阶段本地验证：在 ROS Humble 环境、隔离的 `ROS_DOMAIN_ID=207` 下，运行 `robot_server/test`、`slam_control/test`、`tools/task_service/test_status_reporting.py` 和 `test_power_safety_logging.py`，结果892项通过（119.63秒）。未运行 `robot_server` 的 copyright、flake8、pep257 三个规范检查；未执行发布构建、部署和实机运动验收。生产Python语法、HTTP路由不变、旧恢复方法无残留引用及归档校验另行通过。检查结束清理106个可再生缓存文件，共2,387,467字节；本轮临时脚本、源码对照副本和测试日志从 `/tmp` 清理，不进入源码目录。现场仍需验证拒收后继续、XY复验失败记录、脱困实际里程计，以及返航充电与云端终态。

<details>
<summary>随旧恢复分支退役的33个专用环境项</summary>

以下只列本轮已无生产调用者的项，其它同前缀的共享安全/充电配置仍保留，不能按前缀批量删除。

```text
ROBOT_QUEUE_DOORWAY_CENTERING_DURATION
ROBOT_QUEUE_DOORWAY_CENTERING_ENABLED
ROBOT_QUEUE_DOORWAY_CENTERING_MAX_ATTEMPTS
ROBOT_QUEUE_DOORWAY_CENTERING_MAX_WZ
ROBOT_QUEUE_DOORWAY_CENTERING_MIN_FRONT
ROBOT_QUEUE_DOORWAY_CENTERING_MIN_MOVE
ROBOT_QUEUE_DOORWAY_CENTERING_MIN_SIDE
ROBOT_QUEUE_DOORWAY_CENTERING_SIDE_GAIN
ROBOT_QUEUE_DOORWAY_CENTERING_SPEED
ROBOT_QUEUE_DOORWAY_CENTERING_YAW_GAIN
ROBOT_QUEUE_NAV2_FAILURE_MAX_RECOVERIES
ROBOT_QUEUE_NAV2_FAILURE_MIN_ELAPSED
ROBOT_QUEUE_NAV2_FAILURE_RECOVERY_ENABLED
ROBOT_QUEUE_OBSTACLE_BLOCKED_REPLAN_PERIOD_SEC
ROBOT_QUEUE_OBSTACLE_DYNAMIC_WAIT_SEC
ROBOT_QUEUE_OBSTACLE_FAR_PERSIST_SEC
ROBOT_QUEUE_OBSTACLE_PROBE_SETTLE_SEC
ROBOT_QUEUE_OBSTACLE_PROBE_YAW
ROBOT_QUEUE_OBSTACLE_REPLAN_COOLDOWN_SEC
ROBOT_QUEUE_OBSTACLE_STATE_MACHINE_ENABLED
ROBOT_QUEUE_STUCK_BACKUP_DISTANCE
ROBOT_QUEUE_STUCK_BACKUP_ENABLED
ROBOT_QUEUE_STUCK_BACKUP_SPEED
ROBOT_QUEUE_STUCK_DIRECT_BACKUP_ENABLED
ROBOT_QUEUE_STUCK_GOAL_DISTANCE_SKIP
ROBOT_QUEUE_STUCK_MAX_RECOVERIES
ROBOT_QUEUE_STUCK_MIN_MOVE
ROBOT_QUEUE_STUCK_MIN_YAW
ROBOT_QUEUE_STUCK_RECOVERY_ENABLED
ROBOT_QUEUE_STUCK_SIDE_CLEARANCE_DEADBAND
ROBOT_QUEUE_STUCK_SPIN_DIST
ROBOT_QUEUE_STUCK_SPIN_TIMEOUT
ROBOT_QUEUE_STUCK_TIMEOUT
```
</details>
## 2026-12-16 底盘反馈保护

单点、队列、独立返航在创建运动线程前检查双轮反馈，离桩前再次核对。无效任务保留 attempt_id 并直接写入 FAILED 终态。运行中每 100 ms 及收到最终 /cmd_vel 时检查，故障撤销速度授权、发送零速并取消动作。内部停车不会把故障改成人工取消，急停优先。/nav_state 的 motion.foot_state 提供当前双轮快照，历史故障以对应 task_result 为准。

| reason_code | 判定 |
|---|---|
| FOOT_STATE_UNAVAILABLE | 未收到 /foot_state |
| FOOT_STATE_STALE | 接收年龄超过 0.5 秒、源年龄超出 -0.05 到 0.5 秒或时间戳无效 |
| FOOT_STATE_INCOMPLETE | 未同时收到唯一的 left_wheel 和 right_wheel |
| WHEEL_DRIVER_ERROR | 任一轮 error_code 非零 |
| WHEEL_NO_RESPONSE | 最终输出线速度绝对值至少 0.01 m/s 或角速度绝对值至少 0.03 rad/s，间隔不超过 0.5 秒，连续 2 秒双轮转速为零且轮位不变 |

上述阈值是实现默认值。轮速反馈采用消息头时间，当前发布端未填写关节 valid 字段。只对最终输出计时，安全链停车不累计。故障不进入点位数据重试、跳点或自动返航，任务服务使用既有 PROTECTED 分支。用户确认云端保留 taskStatus=3，failureCode、failureReason 携带故障码和中文原因，有点位时附带 taskPointIndex、pointName。云端界面是否展示这些字段取决于服务端。
