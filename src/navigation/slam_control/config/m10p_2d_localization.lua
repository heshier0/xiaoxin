include "m10p_2d_imu_external_odom.lua"

TRAJECTORY_BUILDER.pure_localization = true
POSE_GRAPH.optimize_every_n_nodes = 10
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 6.  -- 降低动态障碍物对局部匹配的拉扯
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 10.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 40.

POSE_GRAPH.constraint_builder.max_constraint_distance = 0.9 -- 限制约束的最大距离，减少错误匹配的可能性
POSE_GRAPH.constraint_builder.min_score = 0.76
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.82
POSE_GRAPH.global_sampling_ratio = 0.0 -- 导航过程中禁止全局重定位，避免相似门口/走廊误匹配
POSE_GRAPH.global_constraint_search_after_n_seconds = 1e9
POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 5e4
POSE_GRAPH.constraint_builder.loop_closure_rotation_weight = 2e5
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 0.7  -- 重定位只做局部搜索，避免相似墙面错配
return options
