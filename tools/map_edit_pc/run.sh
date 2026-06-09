#!/usr/bin/env bash
# 启动 PC 版地图编辑器（无需 ROS2）
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP_HOME="${MAP_EDIT_HOME:-$SCRIPT_DIR}"
if [[ -d /home/user/map_edit_pc ]] && [[ "$APP_HOME" == "$SCRIPT_DIR" ]]; then
  APP_HOME="/home/user/map_edit_pc"
fi

cd "$APP_HOME"

if [[ -f config.env ]]; then
  # shellcheck disable=SC1091
  source config.env
fi

export PYTHONPATH="$APP_HOME:${PYTHONPATH:-}"

activate_venv() {
  local venv_dir="$1"
  if [[ -f "$venv_dir/bin/activate" ]]; then
    # shellcheck disable=SC1091
    source "$venv_dir/bin/activate"
    return 0
  fi
  return 1
}

if ! activate_venv "$APP_HOME/.venv"; then
  activate_venv "$SCRIPT_DIR/.venv" || true
fi

exec python3 -m map_edit_pc "$@"
