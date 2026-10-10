# xiaoxin.service Startup And Dependency Notes

记录时间：2026-06-10

本文档描述机器人当前实际运行的 `xiaoxin.service` 启动顺序、ROS 依赖链路和关键排查点。重点是说明哪些节点先启动、后续节点依赖哪些 topic/TF，以及为什么 `map -> base_link` 会依赖 IMU、里程计和 Cartographer 定位链路。

## 1. systemd 入口

机器人当前 `/etc/systemd/system/xiaoxin.service`：

```ini
[Unit]
Description=ROS2 Robot Xiaoxin Node
After=network.target time-sync.target
Wants=time-sync.target

[Service]
Type=simple
User=user
Group=user
WorkingDirectory=/home/user
Environment=ROBOT_XIAOXIN_WS=/home/user/robot_xiaoxin_ws
ExecStart=/usr/bin/bash /home/user/start_robot_service.sh
Restart=on-failure
RestartSec=5
StandardOutput=journal
StandardError=journal

[Install]
WantedBy=multi-user.target
```

仓库模板位置：

`src/navigation/robot_server/systemd/xiaoxin.service`

当前机器人实际 unit 和仓库模板的主要差异：

- 机器人实际 unit 设置了 `Environment=ROBOT_XIAOXIN_WS=/home/user/robot_xiaoxin_ws`。
- 机器人实际 unit 使用 `ExecStart=/usr/bin/bash /home/user/start_robot_service.sh`。
- 仓库模板使用 `/usr/bin/bash -lc '/home/user/start_robot_service.sh'`，并预留了 `EnvironmentFile=-/etc/robot/xiaoxin.env` 注释。

## 2. 顶层启动流程

`xiaoxin.service` 只负责拉起 `/home/user/start_robot_service.sh`。真正的 ROS 启动顺序都在脚本里。

总体顺序如下：

```text
systemd
  -> /home/user/start_robot_service.sh
    -> 等待系统时间同步
    -> 配置 ROS 环境和路径
    -> 清理日志
    -> 启动相机、IMU、rosbridge、雷达
    -> 启动底盘控制，产生 /foot_state
    -> 启动 wheel_odometry_ekf，产生 /wheel_odom、/imu/data_nav、/odom、odom->base_link
    -> 等待 /imu/data_raw、/scan、/odom 有样本
    -> 启动 robot_server open_server
       -> open_server 内部启动 Cartographer localization 和 map_server
       -> Cartographer 产生 map->odom
    -> 启动 Nav2 navigation.launch.py
    -> while 循环保活
```

## 3. 环境初始化

脚本先等待时间同步：

```bash
timedatectl status | grep -q "System clock synchronized: yes"
```

最多等待 120 次，每次 `sleep 2`。时间同步后配置：

```bash
export ROS_DOMAIN_ID=29
export RCUTILS_CONSOLE_OUTPUT_FORMAT="[{severity} {date_time_with_ms}] [{name}]: {message}"

source /opt/ros/humble/setup.bash
source /home/user/robot_xiaoxin_ws/install/setup.bash

: "${ROBOT_XIAOXIN_WS:=$HOME/robot_xiaoxin_ws}"
: "${ROBOT_MAP_DIR:=${ROBOT_XIAOXIN_WS}/maps}"
: "${ROBOT_STATE_DIR:=${ROBOT_XIAOXIN_WS}/robot_state}"
: "${ROBOT_LOG_DIR:=${HOME}/ros_log}"
export ROBOT_MAP_DIR ROBOT_STATE_DIR ROBOT_LOG_DIR
```

日志目录默认为：

```text
/home/user/ros_log
```

脚本会清理：

- journald 到 `1M`
- `$HOME/.ros/log`
- `${ROBOT_LOG_DIR}/*.log`

## 4. 硬件与基础通信层

### 4.1 D435i Camera

启动命令：

```bash
ros2 launch realsense_bringup d435i.launch.py
```

日志：

```text
$ROBOT_LOG_DIR/d435i_<timestamp>.log
```

当前导航主链路不直接依赖 D435i 产生 `map -> base_link`，但它属于整机感知栈。

### 4.2 IMU Driver

启动命令：

```bash
ros2 launch yesense_std_ros2 yesense_node.launch.py
```

关键输出：

```text
/imu/data_raw
```

日志：

```text
$ROBOT_LOG_DIR/imu_<timestamp>.log
```

脚本会在后面检查 `/imu/data_raw` 是否有样本。如果没有，会调用 `restart_imu_driver()`：

```text
kill yesense launch/node -> sleep -> 重新 ros2 launch yesense_std_ros2 yesense_node.launch.py
```

### 4.3 rosbridge

启动两个 websocket：

```bash
ros2 run rosbridge_server rosbridge_websocket --port 9091
ros2 run rosbridge_server rosbridge_websocket --port 9092
```

日志：

```text
$ROBOT_LOG_DIR/bridge9091_<timestamp>.log
$ROBOT_LOG_DIR/bridge9092_<timestamp>.log
```

用途通常是给前端或外部系统连接 ROS topic/service。

### 4.4 Laser

启动命令：

```bash
ros2 launch slam_control laser.launch.py serial_no:=_143422072589
```

`laser.launch.py` 启动：

- `lslidar_driver/lslidar_driver_node`
- `base_link -> laser_link` 静态 TF
- `base_link -> gyro_link` 静态 TF

关键输出：

```text
/scan
/tf_static
```

日志：

```text
$ROBOT_LOG_DIR/log_laser_<timestamp>.log
```

## 5. 底盘控制与里程计链路

### 5.1 Robot Control

启动命令：

```bash
ros2 launch robot_5dof_planner robot_5dof_planner.launch.py start_robot_control:=true log_level:=info
```

关键输出：

```text
/foot_state
```

脚本注释里明确：先起底盘和 `/foot_state`，再起轮速和 EKF，最后起 Nav2。

### 5.2 Wheel Odometry + EKF

启动命令：

```bash
ros2 launch slam_control wheel_odometry_ekf.launch.py
```

`wheel_odometry_ekf.launch.py` 当前启动三个节点：

```text
wheel_odom_from_foot
imu_gyro_bias_filter
ekf_filter_node
```

依赖和输出：

| 节点 | 输入 | 输出 | 作用 |
|---|---|---|---|
| `wheel_odom_from_foot` | `/foot_state` | `/wheel_odom` | 将左右轮/底盘状态积分成轮速里程计 |
| `imu_gyro_bias_filter` | `/imu/data_raw`, `/wheel_odom` | `/imu/data_nav` | 发布导航用 IMU，抑制静止时 gyro-z bias |
| `ekf_filter_node` | `/wheel_odom`, `/imu/data_nav` | `/odom`, `odom -> base_link` | robot_localization 融合轮速和 IMU yaw rate |

关键 TF：

```text
odom -> base_link
```

关键 topic：

```text
/wheel_odom
/imu/data_nav
/odom
/tf
```

注意：这里不做无 IMU 备用定位。如果 `/imu/data_nav` 没有发布者，EKF 和 Cartographer 都会缺输入，定位应保持不可用，而不是静默降级继续导航。

## 6. Topic 等待门槛

启动 `wheel_odometry_ekf.launch.py` 后，脚本等待：

```bash
wait_for_topic_sample /imu/data_raw 12
wait_for_topic_sample /scan 12
wait_for_topic_sample /odom 12
```

含义：

- `/imu/data_raw`：IMU 驱动已出原始数据。
- `/scan`：雷达已出激光数据。
- `/odom`：轮速 + IMU EKF 已出 odom。

这些等待只检查 topic 是否有样本，不直接检查 `map -> base_link`。`map -> base_link` 要等后面的 Cartographer localization 成功发布 `map -> odom` 后才完整。

## 7. robot_server 与定位启动

脚本启动：

```bash
ros2 run robot_server open_server
```

启动前会清理旧进程，避免 `/tmp/robot_open_server.lock` 单例锁或 2333 端口被旧进程占用：

```bash
pkill -f "/opt/ros/humble/bin/ros2 run robot_server open_server"
pkill -f "robot_server/open_server"
```

`open_server.py` 的启动逻辑：

```text
open_server
  -> 获取 /tmp/robot_open_server.lock 单例锁
  -> SlamProcessManager(default_cartographer_map_prefix())
     -> change_map(default map)
        -> SimpleCartographerStarter.start_loc()
           -> ros2 launch slam_control localization.launch.py ...
  -> NavigationServer(host=0.0.0.0, port=2333)
```

因此，Cartographer localization 是由 `open_server` 间接启动的，不是在 `start_robot_service.sh` 里直接启动。

### 7.1 localization.launch.py

`SlamProcessManager` 启动定位时会传：

```text
launch_wheel_odometry_ekf:=false
```

原因：`xiaoxin.service` 前面已经启动了 `wheel_odometry_ekf.launch.py`。这里关闭 localization 内部的 wheel EKF，避免第二套 `/wheel_odom`、`/odom`、`odom -> base_link` 冲突。

定位启动内容：

| 节点 | 输入 | 输出 | 作用 |
|---|---|---|---|
| `cartographer_node` | `/scan`, `/imu/data_nav`, `/odom`, pbstream | `map -> odom`, pose/submap 相关输出 | 加载地图并做 localization |
| `map_server` | `<map>.yaml` | `/map` | 提供 Nav2 costmap 使用的栅格地图 |

Cartographer 参数：

```text
configuration_basename:=m10p_2d_localization.lua
map_filename:=/home/user/robot_xiaoxin_ws/maps/myfloor3
```

IMU remap：

```text
/imu -> /imu/data_nav
```

最终完整定位 TF 链：

```text
map -> odom -> base_link
```

如果 `map` frame 不存在，通常是 Cartographer 没有发布 `map -> odom`；需要优先检查 `/scan`、`/imu/data_nav`、`/odom` 和 Cartographer 日志。

## 8. Nav2 启动

脚本最后启动：

```bash
ros2 launch slam_control navigation.launch.py
```

`navigation.launch.py` 主要启动：

- `auto_docking_node`
- `collision_monitor`
- `rotation_safety_filter`
- `nav2_container`
- Nav2 composable nodes：
  - `controller_server`
  - `smoother_server`
  - `planner_server`
  - `behavior_server`
  - `bt_navigator`
  - `waypoint_follower`
  - `velocity_smoother`
  - `lifecycle_manager_navigation`

Nav2 参数文件：

```text
src/navigation/slam_control/params/nav2_params_origin.yaml
```

速度链路：

```text
Nav2 controller
  -> cmd_vel_nav
  -> velocity_smoother
  -> cmd_vel_pre_collision
  -> rotation_safety_filter / collision monitor chain
  -> cmd_vel
```

Nav2 运行依赖：

- `/map`：来自 `map_server`
- `map -> odom -> base_link`：来自 Cartographer + EKF
- `/scan`：costmap、collision monitor、rotation safety filter 使用
- `/odom`：控制器、速度平滑、行为树等使用

## 9. 关键依赖图

```text
/imu/data_raw
  -> imu_gyro_bias_filter
     -> /imu/data_nav
        -> ekf_filter_node
        -> cartographer_node

/foot_state
  -> wheel_odom_from_foot
     -> /wheel_odom
        -> imu_gyro_bias_filter
        -> ekf_filter_node

ekf_filter_node
  -> /odom
  -> odom -> base_link

/scan + /imu/data_nav + /odom + <map>.pbstream
  -> cartographer_node
     -> map -> odom

map -> odom + odom -> base_link
  -> map -> base_link
  -> map_edit robot icon
  -> /current_pose localized=true
  -> Nav2 navigation usable
```

## 10. 常见故障与定位顺序

### 10.1 map_edit 显示 `TF map->base_link unavailable`

优先按这个顺序查：

```bash
ros2 topic hz /imu/data_nav
ros2 topic hz /scan
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo map base_link
curl -s http://127.0.0.1:2333/current_pose
curl -s http://127.0.0.1:2333/nav_state
```

判断方式：

- `/odom` 没有：检查 `/foot_state`、`wheel_odom_from_foot`、`ekf_filter_node`。
- `/imu/data_nav` 没有：检查 `imu_gyro_bias_filter` 是否启动，`/imu/data_raw` 是否有数据。
- `odom -> base_link` 没有：检查 `ekf_filter_node` 和 `ekf_odom.yaml` 输入。
- `odom -> base_link` 有，但 `map` frame 不存在：检查 `cartographer_node`、`/scan`、`/imu/data_nav`、`/odom` 和 pbstream 地图路径。

### 10.2 `navigation_ready=false`

查看：

```bash
curl -s http://127.0.0.1:2333/nav_state
```

重点字段：

```json
{
  "localization": {
    "config": "m10p_2d_localization.lua",
    "mode": "...",
    "navigation_ready": false
  }
}
```

如果 `mode` 长时间停在 `navigation_local_initializing`，通常说明 `map -> base_link` 没有稳定出来。

### 10.3 open_server 没起来或端口不通

查看：

```bash
pgrep -af 'open_server|robot_server'
cat /tmp/robot_open_server.lock
tail -n 200 /home/user/ros_log/log_server_*.log
```

`start_robot_service.sh` 已经在启动前尝试 kill 旧 open_server，正常不应长期卡在单例锁。

### 10.4 Cartographer 没起来

查看：

```bash
pgrep -af 'cartographer_node|localization.launch.py'
tail -n 200 /home/user/ros_log/log_cartographer_*.log
```

注意：Cartographer 日志由 `SlamProcessManager` 写入 `ROBOT_LOG_DIR`，文件名形如：

```text
log_cartographer_<timestamp>.log
```

### 10.5 Nav2 没起来

查看：

```bash
pgrep -af 'navigation.launch.py|nav2_container|controller_server|bt_navigator'
tail -n 200 /home/user/ros_log/log_nav_*.log
```

Nav2 可以已启动但不可用，因为它依赖 localization 先提供完整 TF。

## 11. 当前健康状态参考

一次健康启动后应看到：

```text
systemctl is-active xiaoxin.service
  active

ros2 topic hz /imu/data_nav
  接近 200Hz

ros2 run tf2_ros tf2_echo map base_link
  能输出 Translation / Rotation

curl -s http://127.0.0.1:2333/current_pose
  localized: true

curl -s http://127.0.0.1:2333/nav_state
  localization.navigation_ready: true
```

## 12. 设计约束

- 不启用无 IMU fallback 定位配置。
- 如果 `/imu/data_nav` 不存在，不应让系统静默降级继续导航。
- `wheel_odometry_ekf.launch.py` 是全局唯一的 wheel odom + EKF 启动点。
- `localization.launch.py` 在由 `open_server` 启动时必须保持 `launch_wheel_odometry_ekf:=false`，避免重复发布 `/odom` 和 `odom -> base_link`。
- `map_edit` 的机器人图标依赖 `/current_pose`，而 `/current_pose` 依赖 `map -> base_link`。
