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
: "${ROBOT_LOG_DIR:=${HOME}/ros_log}"
: "${ROBOT_STATE_DIR:=${ROBOT_XIAOXIN_WS}/robot_state}"

# 默认不 source 其它 install（仅 /opt/ros + 本 workspace）
: "${ROBOT_UNDERLAY_SETUPS:=}"

# Cartographer 调试栅格输出目录（可选）
# : "${CARTO_DEBUG_SAVE_STITCHED_GRID:=/tmp}"

export ROBOT_XIAOXIN_WS ROBOT_MAP_DIR ROBOT_DEFAULT_MAP_STEM ROBOT_LOG_DIR ROBOT_STATE_DIR ROBOT_UNDERLAY_SETUPS

# SICK laser mount (base_link -> laser_link), see slam_control/launch/laser.launch.py
: "${ROBOT_LASER_OFFSET_X:=0.3862}"
: "${ROBOT_LASER_OFFSET_Y:=0.0}"
: "${ROBOT_LASER_OFFSET_Z:=0.149}"
: "${ROBOT_LASER_MOUNT_YAW:=0.0}"
export ROBOT_LASER_OFFSET_X ROBOT_LASER_OFFSET_Y ROBOT_LASER_OFFSET_Z ROBOT_LASER_MOUNT_YAW

_LOCAL_OVERRIDE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/robot_site.local.env.sh"
if [ -f "${_LOCAL_OVERRIDE}" ]; then
  # shellcheck source=/dev/null
  source "${_LOCAL_OVERRIDE}"
fi
