include "m10p_2d_imu_external_odom.lua"

options.use_odometry = false
TRAJECTORY_BUILDER.pure_localization = true
TRAJECTORY_BUILDER_2D.use_imu_data = true

-- Wheel odometry is kept out of Cartographer's optimization path here because
-- the localization launch expects Cartographer to publish map->odom directly.
-- EKF still provides odom->base_link for Nav2.
POSE_GRAPH.optimization_problem.odometry_translation_weight = 0
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 0

-- Keep realtime scan matching local.  Wider windows can false-match in similar
-- corridors and make drift jump much earlier.
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.08
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(4.)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 20.
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 2e-1

TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 5.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 80.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 160.

-- Front-only 180-degree scans can produce plausible but wrong submap matches
-- in corridors.  Keep local matching modest, but do not over-tighten global
-- constraints because relocalization needs enough room to recover.
POSE_GRAPH.optimize_every_n_nodes = 20
POSE_GRAPH.constraint_builder.max_constraint_distance = 0.55
POSE_GRAPH.constraint_builder.min_score = 0.82
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.86
POSE_GRAPH.global_sampling_ratio = 0.0
POSE_GRAPH.global_constraint_search_after_n_seconds = 1e9
POSE_GRAPH.constraint_builder.loop_closure_translation_weight = 8e4
POSE_GRAPH.constraint_builder.loop_closure_rotation_weight = 3e5
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 0.35

return options
