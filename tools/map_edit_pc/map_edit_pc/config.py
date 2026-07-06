"""PC 版 map_edit 路径与连接配置（无需 ROS2 环境）。"""

from __future__ import annotations

import os


def home_dir() -> str:
    """应用根目录，默认 /home/user/map_edit_pc。"""
    return os.path.realpath(
        os.path.expanduser(os.environ.get("MAP_EDIT_HOME", "/home/user/map_edit_pc"))
    )


def map_dir() -> str:
    """本地地图目录。"""
    raw = os.environ.get("MAP_EDIT_MAP_DIR", "").strip()
    if raw:
        return os.path.realpath(os.path.expanduser(raw))
    legacy = os.environ.get("ROBOT_MAP_DIR", "").strip()
    if legacy:
        return os.path.realpath(os.path.expanduser(legacy))
    ws = os.environ.get(
        "ROBOT_XIAOXIN_WS",
        os.path.join(os.path.expanduser("~"), "robot_xiaoxin_ws"),
    )
    maps_in_ws = os.path.realpath(os.path.join(ws, "maps"))
    if os.path.isdir(maps_in_ws):
        return maps_in_ws
    return os.path.realpath(os.path.join(home_dir(), "maps"))


def default_map_stem() -> str:
    for key in ("MAP_EDIT_DEFAULT_MAP", "ROBOT_DEFAULT_MAP_STEM"):
        val = os.environ.get(key, "").strip()
        if val:
            return val
    return "myfloor3"


def default_robot_ip() -> str:
    return os.environ.get(
        "MAP_EDIT_ROBOT_IP",
        os.environ.get("MAP_EDIT_ROSBRIDGE_HOST", os.environ.get("ROSBRIDGE_HOST", "192.168.42.1")),
    )


def rosbridge_port() -> int:
    return int(os.environ.get("MAP_EDIT_ROSBRIDGE_PORT", "9091"))


def api_port() -> int:
    return int(os.environ.get("MAP_EDIT_API_PORT", "2333"))
