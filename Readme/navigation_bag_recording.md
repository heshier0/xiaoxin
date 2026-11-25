# 导航 bag 录制

录制由 `robot_server/bag_recorder.py` 独立模块管理。模块只依赖 Python 标准库，通过子进程执行 `ros2 bag record`，不导入 Flask、rclpy 或导航管理器。导航服务仅转发生命周期、真实充电/急停信号、构建标识和关联任务信息。ROS 信号回调只入队，关闭收尾由录包后台处理。

## 默认行为

- `ROBOT_NAV_BAG_ENABLED=false`，生产导航默认不录包，避免诊断订阅与序列化影响控制链；仅在专项排查时显式开启。
- 在发送离桩或 Nav2 动作之前，最多等待 8 秒，确认 `/scan`、`/odom`、`/tf`、`/foot_state` 和 `/wheel_odom` 已完成订阅。订阅不等于消息持续健康；订阅超时或录包失败只记录错误，不阻止导航。
- 每个任务点开始时续用同一录包进程，取消尚未到期的停止期限。点间拍照、等待及随后返航都在同一记录内；录制在离桩准备阶段提前启动，覆盖实际离桩动作。返航调度有整轮总次数和总时长限制，不能靠后台重试无限延长录制。
- 正常轮次只有在本次录制开始后收到新的真实充电接触信号，且关联返航任务 `RETURN_HOME` 成功后才收尾。允许从已离桩状态开始的人工返航，不要求本次会话另有离桩事件，关闭原因为 `charge_contact`。由后台在下一次检查中关闭，不额外尾录。初始缓存充电状态、单纯点位 `SUCCEEDED`、或仅有充电接触但返航未完成，都不能作为正常结束。
- 充电信号来自 `/alarm_state.charge_state.value`：`0` 表示接触充电，`1` 表示未接触，其他值不作为录包判据。接触后再次断开会使此前的接触确认失效；之后必须重新收到接触信号。
- 失败、取消、停滞诊断或急停按异常流程默认继续录制 300 秒（5 分钟），充电接触不会提前截断异常尾录。若尾录期间又按下硬件急停，从新的按下沿重新计时；持续按下状态和重复停止请求不会无限延后期限。
- 普通任务点结束后，如果 300 秒内既没有后续任务，也未满足本轮正常返航接触判据，按 `charge_contact_timeout` 收尾并标记异常；不会把“未接触充电桩”记作正常结束。服务退出时立即正常关闭，不能在进程退出后继续尾录。正常任务期间继续完整录制，不限制为总共 5 分钟。
- 每 60 秒或文件达到 100 MB 时分卷，使用原生 SQLite3，不启用文件压缩。实机连续三轮出现相邻 Zstd 分卷共用压缩流、无法独立读取的问题，因此移除该路径；同时减少在线压缩负载。分卷不会重启订阅。磁盘占用会增加，仍使用下述配额和清理规则。
- 按录制开始时的本地日期，成功记录保留三个自然日，失败或中断记录保留七个自然日；达到期限的已结束记录由日志管理在启动、跨日换日志时清理，录包后台也执行同一期限。活动记录保留到关闭后再按期限清理。总配额默认 6 GB，磁盘预留 2 GB；容量不足时先清理成功记录，再清理失败/急停记录，同级按时间从旧到新。
- 只清理具有 `xiaoxin-nav-bag-v1` 标识的已关闭 `navbag_*` 目录，不处理已有 `bag_diag_*`、人工 bag、符号链接或活动记录。
- 若清理后仍不足，停止或拒绝录包并明确记错，不影响导航。容量为定期检查的软上限，需为当前活动分卷预留空间。
- 录包进程意外退出会保留目录并记录错误，下一次导航开始时尝试重新启动；当前点剩余时间可能缺录，不宣称出现录包故障后仍能无间断记录。

## 数据与目录

录制完整频率的关键导航链路，不降低导航节点自身频率。默认话题见模块的 `NAVIGATION_TOPICS`：原始激光、底盘 `/foot_state`、轮速及诊断、原始及过滤后的 IMU、EKF、AMCL、TF、路径、目标、各级速度命令、消费链健康、急停/充电/电池、头部指令、深度过滤状态和 `/navigation/motion_safety` 的安全停车依据等。高带宽的粒子云、完整 `costmap_raw` 和深度障碍点云不再默认录制，避免诊断进程反过来拖慢 Nav2；专项排查时单独短时录制。对桩记录实际状态 `/auto_dock/state`、`/docking/marker_pose`、重投影误差及 `/docking/perception_status`；后者提供图像输入/接受累计计数、拒绝原因和图像年龄。

`/map`、`/tf_static` 使用 transient-local QoS 补取录制前已发布的样本。各级 `/cmd_vel*` 强制使用 volatile、best-effort 订阅，避免动态发布者发现时错误匹配 durability；其他话题沿用 rosbag 自动匹配的 QoS，保留话题发现，以记录暂时缺失后重新出现的发布者。模块既不会伪造缺失话题消息，也不会向机器人发运动指令。

原始 RGB、深度图像不默认录制。只有 `ROBOT_RECORD_RAW_DEPTH_POINTS=true` 时额外录制三种候选原始深度点云；这些大流量话题会显著改变容量预算。默认记录的深度过滤输出不能替代原始深度专项排查。

根目录继续使用 `ROBOT_BAG_DIR`，默认回退到 `ROBOT_LOG_DIR`，通常是 `/home/user/robot_log`。每个连续录制会话生成：

```text
navbag_20261016_100000_ab12cd34/
  recording.json          # 所属模块、状态、PID、失败优先级和时间
  events.jsonl            # 任务 ID、点位、attempt_id、开始/结束及异常标记
  recorder.log            # 录制器原始输出，包括订阅和丢消息错误
  qos_overrides.yaml
  config/                 # 后台复制的安装配置、行为树及 SHA256
  bag/
    metadata.yaml
    bag_0.db3
    bag_1.db3
```

静态地图本身完整保存在 `/map`。配置快照只复制安装目录中的参数、对桩配置和行为树，不再在导航启动时执行 `ros2 param dump`；运行期参数变化由 `/parameter_events` 记录。

## 配置

在 xiaoxin 的 systemd `Environment`/`EnvironmentFile` 或启动脚本中设置环境变量；不要仅在 `.bashrc` 设置。未设置时使用下表默认值：

| 环境变量 | 默认值 | 含义 |
|---|---:|---|
| `ROBOT_NAV_BAG_ENABLED` | `false` | 导航录制开关；专项排查时显式设为 `true` |
| `ROBOT_NAV_BAG_TAIL_SEC` | `300` | 异常尾录、无后续任务时等待返航接触的超时秒数 |
| `ROBOT_NAV_BAG_SPLIT_SEC` | `60` | 分卷秒数 |
| `ROBOT_NAV_BAG_SPLIT_BYTES` | `100000000` | 单卷字节上限 |
| `ROBOT_NAV_BAG_MAX_BYTES` | `6000000000` | 本模块录制总配额，字节 |
| `ROBOT_NAV_BAG_MIN_FREE_BYTES` | `2000000000` | 最小剩余磁盘空间，字节 |
| `ROBOT_NAV_BAG_READY_TIMEOUT_SEC` | `8` | 首次关键订阅准备等待秒数 |
| `ROBOT_RECORD_RAW_DEPTH_POINTS` | `false` | 原始深度点云专项录制 |

数值必须为正。无效配置会禁用录制并报错，不导致导航服务启动失败。`ROBOT_NAV_BAG_KEEP_HOURS` 已移除，改为上述固定自然日保留期限。旧的 `ROBOT_NAV_DIAGNOSTIC_BAG_SEC` 和按数量保留 10 个 bag 的逻辑已移除，停滞事件会标记当前连续记录，而不是另起 30 秒诊断进程。

## 独立使用与回放

编译安装 `robot_server` 后，可以不启动导航服务，直接使用模块入口录制当前环境中的话题：

```bash
source /opt/ros/humble/setup.bash
source /home/user/robot_xiaoxin_ws/install/setup.bash
export ROS_DOMAIN_ID=31
ros2 run robot_server bag_recorder --directory /home/user/robot_log
```

按 Ctrl+C 或发送 SIGTERM 正常收尾。独立模式持续录制，不采用导航尾录期限。同一目录使用文件锁，不能和自动录制同时启动第二个进程；如果上次的 rosbag 子进程仍在运行，也会拒绝重复录制。

读取时指向 `bag/` 子目录：

```bash
ros2 bag info /home/user/robot_log/navbag_日期_编号/bag
ros2 bag play /home/user/robot_log/navbag_日期_编号/bag
```

导出整份 `navbag_*` 目录，以同时保留配置、事件和录制错误。不要从会话中手动删除单个分卷，避免 `metadata.yaml` 与文件不一致。事故记录应及时导出，失败优先级并不意味着突破磁盘配额永久保存。

## 验证

单元测试覆盖跨点续录、离桩后重新接触和返航成功、旧充电信号、接触丢失、充电确认超时、异常尾录、ROS 信号回调不阻塞、容量/空间不足、历史文件保护、录制器退出和快照超时。历史 Zstd 路径的本地测试未暴露后续实机发现的跨分卷问题。当前验证以原生 SQLite 分卷逐个可读、诊断话题及 QoS 采样为准。

系统需安装 `ros2bag`、`rosbag2_storage_default_plugins` 和 coreutils 的 `nice`。录包以 nice 10 运行，导航与安全链可以优先获得 CPU。当前录制不再调用 Zstd；历史压缩 bag 仍需对应插件读取。默认缓存参数仍需在 RK3588 实机验收磁盘写入和丢消息情况；本地测试不替代现场资源验证。强制断电或 SIGKILL 可能使最后一个活动分卷不完整，60 秒分卷不能保证抵抗所有断电损坏。
