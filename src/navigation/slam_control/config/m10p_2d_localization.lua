include "m10p_2d_imu_external_odom.lua"

TRAJECTORY_BUILDER.pure_localization = true
-- 导航控制优先：减少图优化频率，并让求解线程数匹配 Cartographer 的双核亲和设置。
POSE_GRAPH.optimize_every_n_nodes = 20
POSE_GRAPH.optimization_problem.ceres_solver_options.num_threads = 2
POSE_GRAPH.log_residual_histograms = false
POSE_GRAPH.constraint_builder.log_matches = false

-- 静止充电时不再每 5 秒插入重复节点；发生实际位移或转动时仍会立即插入。
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 60.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 5.  -- 短走廊弱特征下减少相似墙面对位姿的拉扯
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 20.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 80.

-- 允许冻结地图在 1 m 局部窗口内持续拉回累计误差；0.8/0.6 的旧门限会让弱特征走廊长期没有约束。
POSE_GRAPH.constraint_builder.max_constraint_distance = 1.0
-- 提高冻结地图约束采样，配合 anchor-aware trimmer，避免长走廊中全局锚点长期稀疏。
POSE_GRAPH.constraint_builder.sampling_ratio = 0.45
POSE_GRAPH.constraint_builder.min_score = 0.65
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.82
POSE_GRAPH.global_sampling_ratio = 0.0 -- 导航过程中禁止全局重定位，避免相似门口/走廊误匹配
POSE_GRAPH.global_constraint_search_after_n_seconds = 1e9
POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 8e4
POSE_GRAPH.constraint_builder.loop_closure_rotation_weight = 3e5
-- 仍只做局部搜索，避免跳到相似走廊；比旧 0.45 m 窗口多留出连续纠偏余量。
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 0.8

-- pose_graph.lua defaults odom weights to 0; scan matching can slide map->odom in corridors.
-- Bag slide_report: +4.8m over ~20m travel without these constraints.
POSE_GRAPH.optimization_problem.odometry_translation_weight = 5e4
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 5e4

return options
