#!/usr/bin/env bash
set -euo pipefail

echo "[nav_v2] Checking D435i shadow diagnostics without recording raw point clouds."
echo "--- filter status ---"
timeout 5 ros2 topic echo /depth_obstacle_filter/status --once || true

echo "--- local costmap plugins (depth should be absent by default) ---"
ros2 param get /local_costmap/local_costmap plugins || true

echo "--- filtered point topic frequency ---"
timeout 5 ros2 topic hz /depth_obstacles/points || true
