#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "$0")" && pwd)"
fail(){ echo "[FAIL] $*" >&2; exit 1; }
ok(){ echo "[OK] $*"; }

grep -q "NavigationServerV2" "$ROOT/src/navigation/robot_server/robot_server/open_server.py" || fail "v2 server entry"
ok "v2 server entry"
grep -q "amcl_localization.launch.py" "$ROOT/src/navigation/robot_server/robot_server/slam_process_manager.py" || fail "AMCL process manager"
ok "AMCL process manager"
grep -q "package='nav2_amcl'" "$ROOT/src/navigation/slam_control/launch/amcl_localization.launch.py" || fail "AMCL launch"
! grep -q "cartographer_node" "$ROOT/src/navigation/slam_control/launch/amcl_localization.launch.py" || fail "Cartographer leaked into navigation localization"
ok "Cartographer absent from navigation localization"
grep -q "setInitialPoseByPointWithCovariance" "$ROOT/src/navigation/robot_server/robot_server/robot_navigator.py" || fail "covariance-aware initial pose"
ok "AMCL covariance-aware initial pose"
grep -q "queue_stuck_recovery_enabled = False" "$ROOT/src/navigation/robot_server/robot_server/http_server_v2.py" || fail "queue stuck recovery disabled"
grep -q "queue_obstacle_state_machine_enabled = False" "$ROOT/src/navigation/robot_server/robot_server/http_server_v2.py" || fail "queue obstacle state machine disabled"
ok "business-layer motion recoveries disabled"
! grep -q '<Spin ' "$ROOT/src/navigation/slam_control/behavior_trees/nav_v2_replan_wait.xml" || fail "Spin leaked into v2 BT"
! grep -q '<BackUp ' "$ROOT/src/navigation/slam_control/behavior_trees/nav_v2_replan_wait.xml" || fail "BackUp leaked into v2 BT"
! grep -q 'global_costmap/clear_entirely_global_costmap' "$ROOT/src/navigation/slam_control/behavior_trees/nav_v2_replan_wait.xml" || fail "global costmap clear leaked into v2 BT"
ok "v2 BT replans/waits without blind motion recovery"
grep -q "ROBOT_USE_DEPTH_OBSTACLES', 'false'" "$ROOT/src/navigation/slam_control/launch/navigation.launch.py" || fail "depth shadow default"
ok "D435i depth obstacle layer shadow by default"
python3 -m py_compile \
  "$ROOT/src/navigation/robot_server/robot_server/http_server_v2.py" \
  "$ROOT/src/navigation/robot_server/robot_server/open_server.py" \
  "$ROOT/src/navigation/robot_server/robot_server/slam_process_manager.py" \
  "$ROOT/src/navigation/robot_server/robot_server/robot_navigator.py" \
  "$ROOT/src/navigation/slam_control/launch/amcl_localization.launch.py" \
  "$ROOT/src/navigation/slam_control/launch/navigation.launch.py"
ok "Python syntax"
grep -q ': "${ROBOT_USE_DEPTH_OBSTACLES:=false}"' "$ROOT/src/navigation/slam_control/config/robot_site.env.sh" || fail "site env re-enables depth"
grep -q ': "${ROBOT_REQUIRE_DEPTH_OBSTACLES:=false}"' "$ROOT/src/navigation/slam_control/config/robot_site.env.sh" || fail "site env requires depth"
ok "site environment keeps D435i shadow by default"
grep -q "queue_continue_on_segment_failure = False" "$ROOT/src/navigation/robot_server/robot_server/http_server_v2.py" || fail "queue may silently skip failed task points"
ok "queue task points cannot be silently skipped"
grep -q "destroy_subscription(subscription)" "$ROOT/src/navigation/robot_server/robot_server/http_server_v2.py" || fail "legacy Cartographer subscriptions not detached"
ok "legacy Cartographer navigation diagnostics detached"
echo "VERIFY_NAV_V2: PASS"
