#!/usr/bin/env bash
# 从机器人同步 maps 目录到 PC 本地 map_edit_pc/maps
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP_HOME="${MAP_EDIT_HOME:-/home/user/map_edit_pc}"
if [[ ! -d "$APP_HOME" ]]; then
  APP_HOME="$SCRIPT_DIR"
fi

ROBOT_USER="${ROBOT_USER:-user}"
ROBOT_HOST="${1:-${MAP_EDIT_ROBOT_IP:-192.168.42.1}}"
LOCAL_MAP_DIR="${MAP_EDIT_MAP_DIR:-${APP_HOME}/maps}"
REMOTE_WS="${ROBOT_XIAOXIN_WS:-/home/user/robot_xiaoxin_ws}"
REMOTE_MAP_DIR="${REMOTE_WS}/maps"

mkdir -p "$LOCAL_MAP_DIR"

sync_once() {
  local host="$1"
  rsync -avz --progress \
    "${ROBOT_USER}@${host}:${REMOTE_MAP_DIR}/" \
    "${LOCAL_MAP_DIR}/"
}

echo "同步 ${ROBOT_USER}@${ROBOT_HOST}:${REMOTE_MAP_DIR} -> ${LOCAL_MAP_DIR}"
if sync_once "$ROBOT_HOST"; then
  echo "同步完成"
  exit 0
fi

FALLBACK_HOST="${MAP_EDIT_ROBOT_FALLBACK:-192.168.88.75}"
if [[ "$ROBOT_HOST" != "$FALLBACK_HOST" ]]; then
  echo "主地址失败，尝试备用 ${FALLBACK_HOST} ..."
  sync_once "$FALLBACK_HOST"
  echo "同步完成（备用地址）"
else
  exit 1
fi
