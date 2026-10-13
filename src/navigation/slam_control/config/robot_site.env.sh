#!/usr/bin/env bash
# =============================================================================
# 站点路径。默认仅使用本工作空间（ROBOT_XIAOXIN_WS）下的 maps / robot_state。
# 其它 ROS 工作空间 underlay 默认不加载；需要时在 robot_site.local.env.sh 中设置
#   export ROBOT_UNDERLAY_SETUPS="/path/to/other_ws/install/setup.bash"
# =============================================================================

if [ -z "${ROBOT_XIAOXIN_WS:-}" ]; then
  _SITE_FILE="${BASH_SOURCE[0]}"
  _SITE_DIR="$(cd "$(dirname "${_SITE_FILE}")" && pwd)"
  export ROBOT_XIAOXIN_WS="$(cd "${_SITE_DIR}/../../../.." && pwd)"
fi

: "${ROBOT_MAP_DIR:=${ROBOT_XIAOXIN_WS}/maps}"
: "${ROBOT_DEFAULT_MAP_STEM:=myfloor3}"
# : "${ROBOT_DEFAULT_MAP_PATH:=/data/maps/building1}"
: "${ROBOT_LOG_DIR:=/home/user/robot_log}"
: "${ROBOT_STATE_DIR:=${ROBOT_XIAOXIN_WS}/robot_state}"
: "${ROBOT_USE_DEPTH_OBSTACLES:=false}"
: "${ROBOT_REQUIRE_DEPTH_OBSTACLES:=false}"
: "${ROBOT_RECORD_RAW_DEPTH_POINTS:=false}"
: "${ROBOT_DOCK_CLEARANCE_SPEED:=0.10}"
: "${ROBOT_DOCK_CLEARANCE_MIN_DISTANCE:=0.20}"
: "${ROBOT_DOCK_CLEARANCE_MAX_DISTANCE:=0.45}"
: "${ROBOT_DOCK_CLEARANCE_CHARGE_SIGNAL_MAX_AGE:=2.0}"

# AMCL runtime health: 3s is only a soft refresh threshold.  Navigation is
# rejected only if a no-motion refresh cannot recover a pose older than 15s.
: "${ROBOT_AMCL_MAX_AGE_SEC:=3.0}"
: "${ROBOT_AMCL_HARD_MAX_AGE_SEC:=15.0}"
: "${ROBOT_AMCL_REFRESH_WAIT_SEC:=1.2}"
: "${ROBOT_AMCL_REFRESH_POLL_SEC:=0.05}"

# Current docking attempt must be acknowledged by status_v2 promptly.
: "${ROBOT_DOCKING_ATTEMPT_ACK_TIMEOUT_SEC:=3.0}"

# 默认不 source 其它 install（仅 /opt/ros + 本 workspace）
: "${ROBOT_UNDERLAY_SETUPS:=}"

# Cartographer 调试栅格输出目录（可选）
# : "${CARTO_DEBUG_SAVE_STITCHED_GRID:=/tmp}"

export ROBOT_XIAOXIN_WS ROBOT_MAP_DIR ROBOT_DEFAULT_MAP_STEM ROBOT_LOG_DIR ROBOT_STATE_DIR ROBOT_UNDERLAY_SETUPS
export ROBOT_USE_DEPTH_OBSTACLES ROBOT_REQUIRE_DEPTH_OBSTACLES ROBOT_RECORD_RAW_DEPTH_POINTS
export ROBOT_DOCK_CLEARANCE_SPEED ROBOT_DOCK_CLEARANCE_MIN_DISTANCE ROBOT_DOCK_CLEARANCE_MAX_DISTANCE
export ROBOT_DOCK_CLEARANCE_CHARGE_SIGNAL_MAX_AGE
export ROBOT_AMCL_MAX_AGE_SEC ROBOT_AMCL_HARD_MAX_AGE_SEC ROBOT_AMCL_REFRESH_WAIT_SEC ROBOT_AMCL_REFRESH_POLL_SEC
export ROBOT_DOCKING_ATTEMPT_ACK_TIMEOUT_SEC

_LOCAL_OVERRIDE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/robot_site.local.env.sh"
if [ -f "${_LOCAL_OVERRIDE}" ]; then
  # shellcheck source=/dev/null
  source "${_LOCAL_OVERRIDE}"
fi
