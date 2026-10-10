#!/usr/bin/env bash
# Lightweight navigation evidence capture. Run independently from Nav2.
# Output includes ROS topics, the deployed git revision and environment.
set -euo pipefail
ROOT="${XIAOXIN_NAV_BAG_DIR:-/var/log/xiaoxin/nav_bags}"
MAX_MB="${XIAOXIN_NAV_BAG_MAX_MB:-4096}"
SEGMENT_MB="${XIAOXIN_NAV_BAG_SEGMENT_MB:-256}"
mkdir -p "$ROOT"
if ! ros2 bag record --help 2>&1 | grep -q -- '--max-bag-size'; then
  echo "rosbag2 splitting unsupported" >&2
  exit 2
fi
if ! ros2 bag record --help 2>&1 | grep -q -- 'storage'; then
  echo "rosbag2 CLI unavailable" >&2
  exit 2
fi
# Delete only completed past runs; never delete a running recording.
prune() {
  local used
  used=$(du -sm "$ROOT" | awk '{print $1}')
  while [ "$used" -gt "$MAX_MB" ]; do
    local oldest
    oldest=$(find "$ROOT" -mindepth 1 -maxdepth 1 -type d -name 'run_*' ! -name "$(basename "$RUN")" -printf '%T@ %p\n' | sort -n | head -n1 | cut -d' ' -f2-)
    [ -n "$oldest" ] || break
    rm -rf -- "$oldest"
    used=$(du -sm "$ROOT" | awk '{print $1}')
  done
}
RUN="$ROOT/run_$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$RUN"
trap 'prune || true' EXIT
{ date -Is; uname -a; ros2 --help | head -n 1; git rev-parse HEAD 2>/dev/null || true; } > "$RUN/runtime.txt"
ros2 topic list -t > "$RUN/topics.txt" || true
# Topics absent on a specific deployed build are harmless: rosbag subscribes
# when they appear. Verify exact cmd_vel topic names on each robot.
# A background monitor enforces the total quota while recording.
# It only deletes old completed runs, never the current one.
(while sleep 60; do prune || true; done) &
MONITOR_PID=$!
trap 'kill "$MONITOR_PID" 2>/dev/null || true; prune || true' EXIT
ros2 bag record -s mcap --max-bag-size "$((SEGMENT_MB * 1024 * 1024))" \
  -o "$RUN/rosbag" \
  /scan /amcl_pose /odom /tf /tf_static /map /plan \
  /cmd_vel /cmd_vel_smoothed /cmd_vel_nav \
  /global_costmap/costmap /local_costmap/costmap \
  /navigate_to_pose/_action/feedback
