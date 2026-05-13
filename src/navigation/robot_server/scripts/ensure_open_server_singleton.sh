#!/usr/bin/env bash
set -eo pipefail

PORT="${1:-2333}"
: "${ROBOT_XIAOXIN_WS:=$HOME/robot_xiaoxin_ws}"
WS="${WS:-$ROBOT_XIAOXIN_WS}"
LOG_DIR="${LOG_DIR:-${ROBOT_LOG_DIR:-$HOME/ros_log}}"
LOG_FILE="${LOG_DIR}/open_server_singleton.log"

mkdir -p "${LOG_DIR}"

# Stop old duplicated launch wrappers and python entrypoints.
pkill -f "/opt/ros/.*/bin/ros2 run robot_server open_server" 2>/dev/null || true
pkill -f "install/robot_server/lib/robot_server/open_server" 2>/dev/null || true

source /opt/ros/humble/setup.bash
source "${WS}/install/setup.bash"

nohup taskset -c 1-4 ros2 run robot_server open_server --port "${PORT}" >> "${LOG_FILE}" 2>&1 &
echo "started open_server on port ${PORT}, log=${LOG_FILE}"
