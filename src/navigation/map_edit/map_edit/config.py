"""路径与连接配置，ROS2 与 PC 版共用。"""

from __future__ import annotations

import os


def is_pc_mode() -> bool:
    """True when running standalone on PC (no slam_control in environment)."""
    if os.environ.get("MAP_EDIT_HOME", "").strip():
        return True
    try:
        import slam_control.site_paths  # noqa: F401
        return False
    except ImportError:
        return True


def home_dir() -> str:
    """PC 应用根目录，默认 /home/user/map_edit_pc。"""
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
    try:
        from slam_control.site_paths import map_dir as site_map_dir
        return site_map_dir()
    except ImportError:
        ws = os.environ.get(
            "ROBOT_XIAOXIN_WS",
            os.path.join(os.path.expanduser("~"), "robot_xiaoxin_ws"),
        )
        return os.path.realpath(os.path.join(ws, "maps"))


def default_map_stem() -> str:
    for key in ("MAP_EDIT_DEFAULT_MAP", "ROBOT_DEFAULT_MAP_STEM"):
        val = os.environ.get(key, "").strip()
        if val:
            return val
    try:
        from slam_control.site_paths import default_map_stem as site_stem
        return site_stem()
    except ImportError:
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
