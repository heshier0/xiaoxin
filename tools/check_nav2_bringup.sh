#!/usr/bin/env bash
set -euo pipefail

echo "== lifecycle nodes =="
ros2 lifecycle get /controller_server
ros2 lifecycle get /planner_server
ros2 lifecycle get /bt_navigator
ros2 lifecycle get /velocity_smoother || true
ros2 lifecycle get /collision_monitor || true

echo "== action servers =="
ros2 action list | grep -E '/navigate_to_pose|/compute_path_to_pose'

echo "== cmd topics =="
ros2 topic info /cmd_vel_nav -v
ros2 topic info /cmd_vel_pre_collision -v
ros2 topic info /cmd_vel -v
