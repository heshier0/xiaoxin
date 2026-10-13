# 动态障碍反应距离与模式

以下数值来自仓库当前参数文件，是观测与限速阈值，不保证机器人一定在某距离转向。现场速度、障碍形状、代价地图更新和可通行宽度会改变实际反应。

## 先确认运行模式

`ROBOT_USE_DEPTH_OBSTACLES=false` 为默认：`navigation.launch.py` 加载 `nav2_params_origin.yaml`，局部与全局 costmap 均以 `/scan` 为动态障碍源，深度 VoxelLayer 未加入插件列表。设为 `true` 时改用 `nav2_params_depth_obstacles.yaml`，局部 VoxelLayer 和全局 ObstacleLayer 接收 `/depth_obstacles/points`。`ROBOT_REQUIRE_DEPTH_OBSTACLES=true` 还会让导航请求受深度健康门禁约束；它要求同时启用深度模式。

## 参数层级

| 阶段 | 默认激光模式 | 可选深度模式 |
| --- | --- | --- |
| 局部障碍标记 | `/scan`，`obstacle_max_range=2.8 m` | 激光加深度；深度 `0.45–2.2 m`，高度 `0.12–1.2 m` |
| 全局障碍标记 | `/scan`，`obstacle_max_range=3.2 m` | 激光加深度 `depth_obstacle_layer`；以深度 YAML 的实时值为准 |
| 路径重算 | 单点及多点行为树 `RateController hz=1.0` | 相同 |
| 路径跟踪 | RPP，`desired_linear_vel=0.30 m/s`，`lookahead_dist=0.85 m` | 相同 |
| RPP 近场碰撞预测 | `max_allowed_time_to_collision_up_to_carrot=1.0 s` | 相同 |
| 最终安全链 | `collision_monitor` 以 `/scan` 观测，随后 `rotation_safety_filter` | 相同 |

`front_stop_base_distance=0.33 m`、`front_stop_speed_gain=0.80` 是定制控制器前向限速配置；它们不是整机唯一停车距离。`collision_monitor` 的减速/停车多边形、机器人 footprint 与速度有关，应直接查看当前 YAML。深度进入全局 costmap 只发生在深度模式，旧版“深度仅 local costmap”的结论已不适用。

## 如何判断是否绕行

1. 查看 `/global_costmap/costmap` 与 `/plan`：障碍进入全局地图、通道足够宽时，下次规划可能得到绕行路径。
2. 查看 `/local_costmap/costmap`、`/cmd_vel_controller` 与 `/cmd_vel_nav`：区分控制器限速和速度复用器输出。
3. 查看 `/cmd_vel_pre_collision`、`/cmd_vel_collision`、`/cmd_vel`：区分平滑、碰撞监控与最终旋转安全过滤。
4. 若启用深度，再看 `/depth_obstacle_filter/status` 与 `/depth_obstacles/points`；未启用时不以深度话题缺失判定导航故障。

现场测试步骤见 [`depth_obstacle_field_test.md`](depth_obstacle_field_test.md)，完整链路见 [`nav.md`](nav.md)。
