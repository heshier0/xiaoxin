#!/usr/bin/env bash
set -u

fail=0
check_topic() {
  local topic="$1"
  if ros2 topic list | grep -Fxq "$topic"; then
    echo "[OK] topic $topic"
  else
    echo "[FAIL] missing topic $topic"
    fail=1
  fi
}

check_node_any() {
  local pattern="$1"
  if ros2 node list 2>/dev/null | grep -Eq "$pattern"; then
    echo "[OK] node matching $pattern"
  else
    echo "[WARN] no node matching $pattern"
  fi
}

echo "=== xiaoxin_nav_v2 prerequisites ==="
check_topic /scan
check_topic /odom
check_topic /wheel_odom
check_topic /imu/data_raw
check_node_any '(^|/)ekf_filter_node$'
check_node_any '(^|/)wheel_odom_from_foot$'

echo "--- odom -> base_link TF ---"
if timeout 3 ros2 run tf2_ros tf2_echo odom base_link >/tmp/nav_v2_tf_check.txt 2>&1; then
  echo "[OK] odom -> base_link TF"
else
  echo "[FAIL] odom -> base_link TF unavailable"
  tail -20 /tmp/nav_v2_tf_check.txt 2>/dev/null || true
  fail=1
fi

echo "--- map / AMCL state (may be absent before open_server starts localization) ---"
ros2 node list 2>/dev/null | grep -E '(^|/)(amcl|map_server|cartographer_node)$' || true

if [ "$fail" -ne 0 ]; then
  echo "NAV_V2_PREREQUISITES: FAIL"
  exit 1
fi
echo "NAV_V2_PREREQUISITES: PASS"
