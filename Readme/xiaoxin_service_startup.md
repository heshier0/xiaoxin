# xiaoxin.service 启动与依赖

本页以仓库当前启动入口为准。Debian 包与旧工作区部署使用不同的 systemd unit；目标机的实际值请用 `systemctl cat xiaoxin.service` 和 `systemctl show xiaoxin.service -p Environment` 核对。

## 服务入口与配置

| 部署方式 | unit 与脚本 | 默认运行目录 |
| --- | --- | --- |
| Debian 包 | `packaging/xiaoxin.service` → `packaging/start_robot_service.sh` | `/var/lib/robot-xiaoxin`；配置文件 `/etc/robot-xiaoxin/default.env` |
| 旧工作区 | `src/navigation/robot_server/systemd/xiaoxin.service` → 仓库根目录的 `start_robot_service.sh`，部署到 `/home/user/start_robot_service.sh` | `/home/user` |

旧工作区首次改造需更新 `/home/user/start_robot_service.sh`；`robot_server.daily_log`、定位模块和 launch 文件均随 `install` 部署。完成这次启动入口更新后，后续代码部署无需额外复制日志执行文件。

包内脚本默认 `ROS_DOMAIN_ID=31`、HTTP 2333、rosbridge 9091/9092；环境变量可覆盖。地图、状态和日志默认分别在 `/var/lib/robot-xiaoxin/maps`、`/var/lib/robot-xiaoxin/state`、`/home/user/robot_log`。工作区的站点默认值在 `src/navigation/slam_control/config/robot_site.env.sh`，本地覆盖文件是 `robot_site.local.env.sh`。两套部署的路径不可混用。

2026-11-09 的工作区部署已改为实体 `colcon build --merge-install` 安装，运行中的 `install/` 不允许符号链接或 `.egg-link`，Python模块、配置和动态库不依赖 `src/`、`build/`。旧安装和回滚材料仅保存在 `releases/rpp_front_20261109/before/`，不用于正常启动。详见[部署验收记录](../analysis/deploy_rpp_front_20261109/部署记录.md)。

## 包内启动顺序

1. 等待 `/run/systemd/timesync/synchronized`，最多 30 秒；超时后继续启动。
2. 加载 ROS 2 Humble、主工作区和包内 Yesense setup，设置日志和站点目录。
3. 启动 D435i、Yesense IMU、两个 rosbridge 与激光。
4. 启动 `robot_5dof_planner`（包含底盘控制）和 `wheel_odometry_ekf.launch.py`；后者产生 `/wheel_odom`、滤波 IMU `/imu/data_nav` 和 EKF `/odom`。
5. 对 `/imu/data_raw`、`/scan`、`/odom` 各等待最多 12 秒有样本；IMU 首次超时会重启驱动并再等一次。这些超时只记警告，脚本继续启动。
6. 启动 `robot_server open_server`。当前入口实例化 `NavigationServer`，由 `SlamProcessManager` 启动 `amcl_localization.launch.py`（`launch_wheel_odometry_ekf:=false`），加载地图 YAML、`map_server` 和 AMCL。`/map` 与 `map→odom` 就绪仍需由定位健康检查确认。
7. 启动 `navigation.launch.py`，进入保活循环。Nav2 的生命周期管理器负责激活导航节点，`map_server` 由定位侧管理。

`ROBOT_USE_DEPTH_OBSTACLES` 默认 `false`；设为 `true` 才选用深度参数文件。`ROBOT_REQUIRE_DEPTH_OBSTACLES` 默认 `false`，若设为 `true`，必须同时启用前者。相机进程启动不表示导航必须依赖深度。

## 导航依赖与速度链

```text
/foot_state → /wheel_odom → EKF /odom → odom→base_link
/map YAML + /scan + /odom → AMCL → map→odom
/map + /scan + /odom + TF → Nav2

controller/recovery/alignment → velocity_command_mux → /cmd_vel_nav
→ velocity_smoother → /cmd_vel_pre_collision
→ collision_monitor → /cmd_vel_collision
→ rotation_safety_filter → /cmd_vel
```

EKF 当前 `imu0_config` 全为 `false`，不能把 `/imu/data_nav` 已发布等同于 EKF 正在融合 IMU。Cartographer 仍用于建图、地图更新与旧定位流程；当前 `open_server` 的导航定位入口是 AMCL。


机器人从固定充电桩启动时，以当前地图的 `tag_0` 推算底盘初始位姿。AMCL 在首次导航前若偏离该桩位超过 0.20 m，会将定位标为不可信并拒绝导航；`/nav_state.localization.dock_drift_m` 给出偏移量。此时 `/current_pose` 不再返回可用于 Web 绘图的位姿。MCU 充电接触是一次性事件；重启后未收到信号时 `charge_signal_active=null`，系统仍锁存 `dock_departure_pending=true`，首个运动任务须由里程计确认脱桩后才能交给 Nav2。`tag_0` 邻近判断继续作为运行期间的脱桩兜底。

当前充电对接沿用机器人现场版本：ArUco 接管运动时，AMCL 继续更新，不临时放大运动更新阈值或暂停无运动刷新；确认充电接触后仍执行桩位重新校准。

## 排查顺序

```bash
systemctl cat xiaoxin.service
systemctl status xiaoxin.service
journalctl -u xiaoxin.service -b -n 100 --no-pager
curl -s http://127.0.0.1:2333/nav_state
```

检查 ROS 话题前，先按目标机的 unit 环境设置 `ROS_DOMAIN_ID` 并加载其 `setup.bash`。再检查 `/foot_state`、`/odom`、`/scan`、`/map`、`/amcl_pose` 和 `map→base_link`。`systemctl active` 只代表服务进程在运行；能否导航以 `/nav_state`、定位健康状态和 Nav2 lifecycle 为准。两种部署的主服务输出按本地日期追加到 `/home/user/robot_log/xiaoxin_YYYYMMDD.log`，跨午夜自动换文件。定位输出并入这份每日日志；ROS 节点文件日志已关闭，`ros2 launch` 自身的临时日志写入 `/tmp`。同目录的任务服务和 UDP 调试日志按最近三个自然日清理；仍被进程打开的旧文件会在关闭后清理。

导航诊断使用 `NAV_EVENT` 加单行 JSON，直接进入同一份 `xiaoxin_YYYYMMDD.log`，不另建事件文件。事件包含版本、服务运行编号、任务编号、attempt_id 和动作编号；无业务编号的手动任务用 log_task_id 关联。启动时写入 service_started 事件；状态变化、硬件输入变化、离桩依据、安全停车、脱困候选及任务终态即时记录。直接运动每秒记录一次请求与反馈，任务活动时每两秒记录一次各级速度及新鲜度、地图位置和里程计位置/速度；动作结束给出实际里程计端点位移和净转角，两者不是累计路程或累计旋转圈数。安全检查会给出具体拒绝分支、命中回波/缺失观测、足迹及触发阈值。充电话题是无硬件时间戳的 String 消息，因此日志记录的是接收时刻，不将其冒充为硬件采样时刻。

相同安全提示每 30 秒最多重复一次，停车原因变化即时记录；AMCL 静止刷新、平滑器接收路径和诊断用途的编码器比例提示每分钟保留一个样本，另用 `LOG_REPEAT` 记录省略数量。真实编码器异常、其它警告、错误及结构化事件不经过上述文本过滤。业务服务取消整份 nav_state 的周期打印，摘要变化时立即记录，不变时每分钟一条；该摘要继续进入原 tauri_ros_service 日志，机器人端的关键状态变化直接写入 xiaoxin 日志。

日志管理在启动、跨日换日志时按录制开始日期清理已结束导航 bag：成功包保留三个自然日，失败/中断包保留七个自然日；活动录制和仍被进程打开的文件跳过。bag 使用 `ROBOT_BAG_DIR`，未设置时与文本日志同目录；录包后台采用相同期限，磁盘压力下仍先清理成功包再清理失败包。原始录包默认开关不变；每次任务会在 xiaoxin 日志中明确记录开关、路径及启动错误，避免把没有录包误认为证据完整。详细规则见 [`navigation_bag_recording.md`](navigation_bag_recording.md)。

部署步骤与目录布局见 [`../packaging/README.md`](../packaging/README.md)；导航配置见 [`nav.md`](nav.md)。
