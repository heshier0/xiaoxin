# 小新机器人建图与定位

仓库当前有两条定位相关路径：日常导航用 AMCL；Cartographer 用于建图、增量更新和保留的旧定位 launch。`robot_server open_server` 实例化 `NavigationServerV2`，`SlamProcessManager` 默认拉起 `amcl_localization.launch.py`。目标机若运行旧部署，先核对 unit、进程和地图版本。

## 日常导航：AMCL

`src/navigation/slam_control/launch/amcl_localization.launch.py` 启动 `map_server`、`amcl` 和定位生命周期管理器。地图文件默认是 `ROBOT_MAP_DIR/ROBOT_DEFAULT_MAP_STEM.yaml`；默认 stem 为 `myfloor3`。整机脚本先启动 `wheel_odometry_ekf.launch.py`；`SlamProcessManager` 启动 AMCL 时明确传入 `launch_wheel_odometry_ekf:=false`，避免第二套 EKF。手动独立启动 AMCL 时，`amcl_localization.launch.py` 的该参数默认 `true`。

```text
/foot_state → wheel_odom_from_foot → /wheel_odom → EKF /odom → odom→base_link
/map YAML/PGM → map_server /map
/scan + /map + /odom → AMCL /amcl_pose + map→odom
```

AMCL 参数见 `src/navigation/slam_control/params/amcl_params.yaml`。服务端对 `/amcl_pose` 的新鲜度、协方差和收敛状态做检查；`ROBOT_AMCL_MAX_AGE_SEC` 默认 3 秒为软阈值，`ROBOT_AMCL_HARD_MAX_AGE_SEC` 默认 15 秒为硬阈值。现场覆盖仍以实际环境为准。EKF 当前 `imu0_config` 全为 `false`，虽然滤波 IMU 话题存在，也不能据此认为 EKF 已融合 IMU。

## 建图与地图更新：Cartographer

| 入口 | 用途 | 主要产物 |
| --- | --- | --- |
| `imu_mapping.launch.py` / `mapping.launch.py` | 从零建图，默认 `m10p_2d_imu.lua` | Cartographer 子图、`/map`、保存后的 `.pbstream` 与 `.yaml/.pgm` |
| `update_mapping.launch.py` | 从已有 `.pbstream` 增量建图 | 更新后的地图文件 |
| `localization.launch.py` | 保留的 Cartographer 定位路径 | `map→odom`、地图与定位诊断 |
| `amcl_localization.launch.py` | 当前导航定位路径 | `map_server`、AMCL |

Cartographer 建图默认订阅 `/scan` 与重映射后的 `/imu/data_raw`；`m10p_2d_imu_external_odom.lua` 仅在外部轮速 EKF 已运行且确需外部里程计时选择。`mapping.launch.py` 默认 `cartographer_config=m10p_2d_imu.lua`。Lua 配置位于 `src/navigation/slam_control/config/`，主文件有 `m10p_2d_imu.lua`、`m10p_2d_update.lua` 和 `m10p_2d_localization.lua`。

保存或切换地图时，`.yaml/.pgm` 与 `.pbstream` 要属于同一地图版本；AMCL 导航使用栅格地图，增量建图依赖 pbstream。业务层的地图模式切换与文件路径由 `SlamProcessManager` 管理。具体 HTTP 操作与错误见 [`map_edit_user_errors_guide.md`](map_edit_user_errors_guide.md)。

## 现场确认

```bash
ros2 node list | grep -E 'amcl|cartographer|map_server|ekf'
ros2 topic echo /amcl_pose --once
ros2 topic echo /map --once --field info
curl -s http://127.0.0.1:2333/nav_state
```

运行这些命令前需加载目标机的 ROS 环境及 `ROS_DOMAIN_ID`。日常导航应有 AMCL；建图模式则可能出现 Cartographer。导航栈见 [`nav.md`](nav.md)。
