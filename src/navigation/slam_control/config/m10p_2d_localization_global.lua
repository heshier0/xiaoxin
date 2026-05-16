include "m10p_2d_localization.lua"

POSE_GRAPH.global_sampling_ratio = 0.003
POSE_GRAPH.global_constraint_search_after_n_seconds = 2.0

POSE_GRAPH.constraint_builder.min_score = 0.68
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.72

POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 6.0
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.angular_search_window = math.rad(180.)

return options
