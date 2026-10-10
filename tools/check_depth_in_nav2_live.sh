#!/usr/bin/env bash
set -e

echo "== local costmap plugins =="
ros2 param get /local_costmap/local_costmap plugins

echo "== depth status =="
timeout 5 ros2 topic echo /depth_obstacle_filter/status --once --full-length

echo "== depth obstacle points hz =="
timeout 8 ros2 topic hz /depth_obstacles/points --window 10 || true

echo "== local costmap hz =="
timeout 8 ros2 topic hz /local_costmap/costmap --window 5 || true

echo "== controller =="
ros2 param get /controller_server controller_plugins
ros2 param get /controller_server FollowPath.plugin
