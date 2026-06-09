"""PC 版 map_edit 路径与连接配置（无需 ROS2 环境）。"""

from __future__ import annotations

import os


def home_dir() -> str:
    """应用根目录，默认 /home/user/map_edit_pc。"""
    return os.path.realpath(
        os.path.expanduser(os.environ.get("MAP_EDIT_HOME", "/home/user/map_edit_pc"))
    )


def map_dir() -> str:
    """本地地图目录，默认 <MAP_EDIT_HOME>/maps，即 /home/user/map_edit_pc/maps。"""
    raw = os.environ.get("MAP_EDIT_MAP_DIR", "").strip()
    if raw:
        return os.path.realpath(os.path.expanduser(raw))
    legacy = os.environ.get("ROBOT_MAP_DIR", "").strip()
    if legacy:
        return os.path.realpath(os.path.expanduser(legacy))
    return os.path.realpath(os.path.join(home_dir(), "maps"))


def default_map_stem() -> str:
    return os.environ.get("MAP_EDIT_DEFAULT_MAP", os.environ.get("ROBOT_DEFAULT_MAP_STEM", "myfloor3"))


def default_robot_ip() -> str:
    return os.environ.get(
        "MAP_EDIT_ROBOT_IP",
        os.environ.get("MAP_EDIT_ROSBRIDGE_HOST", os.environ.get("ROSBRIDGE_HOST", "192.168.42.1")),
    )


def rosbridge_port() -> int:
    return int(os.environ.get("MAP_EDIT_ROSBRIDGE_PORT", "9091"))


def api_port() -> int:
    return int(os.environ.get("MAP_EDIT_API_PORT", "2333"))
