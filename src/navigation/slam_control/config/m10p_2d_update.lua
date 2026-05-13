include "m10p_2d_imu.lua"

-- TRAJECTORY_BUILDER.pure_localization = true
-- POSE_GRAPH.optimize_every_n_nodes = 20
-- TRAJECTORY_BUILDER_2D.ceres_scan_matcher.occupied_space_weight = 10.  -- 增强当前激光点云与已有子图匹配的紧密程度

-- 开启清理模式 (Overlapping Submaps Trimmer)
TRAJECTORY_BUILDER.overlapping_submaps_trimmer_2d = {
  fresh_submaps_count = 3,      -- 每个区域只保留 1 个最新的子图（最激进的清理）
  min_covered_area = 2,
  min_added_submaps_count = 1,  -- 每增加 1 个子图就尝试进行一次清理
}

return options