-- Standalone SLAM for map_edit: Cartographer publishes map->odom->base_link.
-- Scan-only fallback when IMU is unavailable; use m10p_2d_imu.lua if IMU is healthy.
include "m10p_2d.lua"

return options
