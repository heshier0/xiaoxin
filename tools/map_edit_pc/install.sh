#!/usr/bin/env bash
# 安装 PC 版 map_edit 到 /home/user/map_edit_pc
set -euo pipefail

INSTALL_ROOT="${MAP_EDIT_INSTALL_ROOT:-/home/user/map_edit_pc}"
SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [[ "$(id -u)" -ne 0 ]] && [[ ! -w "$(dirname "$INSTALL_ROOT")" ]]; then
  echo "需要写入 ${INSTALL_ROOT}，请使用 sudo 或确保父目录可写"
  exit 1
fi

mkdir -p "$INSTALL_ROOT/maps"
rsync -a --delete \
  --exclude '__pycache__' \
  --exclude '*.pyc' \
  --exclude '.venv' \
  "$SRC_DIR/" "$INSTALL_ROOT/"

cd "$INSTALL_ROOT"

venv_ok() {
  [[ -f .venv/bin/activate ]] && [[ -x .venv/bin/python ]]
}

ensure_venv() {
  if venv_ok; then
    return 0
  fi
  if [[ -d .venv ]]; then
    echo "检测到不完整的 .venv，正在重建 …"
    rm -rf .venv
  fi
  if ! command -v python3 >/dev/null; then
    echo "错误: 未找到 python3"
    return 1
  fi
  if ! python3 -m venv .venv; then
    echo "错误: 无法创建虚拟环境。"
    echo "请先安装: sudo apt install python3-venv python3-pip"
    return 1
  fi
  venv_ok
}

install_python_deps() {
  if ensure_venv; then
    # shellcheck disable=SC1091
    source .venv/bin/activate
    python -m pip install -U pip
    python -m pip install -r requirements.txt
    return 0
  fi

  echo "警告: 虚拟环境不可用，尝试用系统 Python 安装依赖 …"
  if python3 -m pip install -r requirements.txt; then
    return 0
  fi
  echo "错误: 依赖安装失败。请执行:"
  echo "  sudo apt install python3-venv python3-pip"
  echo "  sudo bash install.sh"
  return 1
}

install_python_deps

chmod +x run.sh sync_maps_from_robot.sh 2>/dev/null || true

echo ""
echo "安装完成: $INSTALL_ROOT"
echo "启动: $INSTALL_ROOT/run.sh [机器人IP]"
echo "地图目录: $INSTALL_ROOT/maps"
