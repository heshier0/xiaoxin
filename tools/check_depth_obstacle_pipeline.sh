#!/usr/bin/env bash
set -euo pipefail

echo "[nav_v2] D435i is shadow-only by default. This command is diagnostic; it does not enable depth costmaps."
echo "--- topic type ---"
ros2 topic list -t | grep -E '^/depth_obstacles/points|^/depth_obstacle_filter/status' || true

echo "--- filtered pointcloud frequency (Ctrl-C to stop) ---"
timeout 5 ros2 topic hz /depth_obstacles/points || true

echo "--- transform ---"
timeout 5 ros2 run tf2_ros tf2_echo base_link camera_lower_depth_optical_frame || true

echo "--- local costmap plugins (depth should be absent in default nav_v2 mode) ---"
ros2 param get /local_costmap/local_costmap plugins || true

echo "--- latest depth filter status ---"
timeout 3 ros2 topic echo --once /depth_obstacle_filter/status || true
