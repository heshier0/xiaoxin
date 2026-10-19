"""Site paths: defaults match config/robot_site.env.sh; override via environment."""

from __future__ import annotations

import os


def _home() -> str:
    return os.path.expanduser("~")


def xiaoxin_ws_root() -> str:
    """Workspace root; default ~/robot_xiaoxin_ws."""
    return os.path.realpath(
        os.path.expanduser(
            os.environ.get("ROBOT_XIAOXIN_WS", os.path.join(_home(), "robot_xiaoxin_ws"))
        )
    )


def map_dir() -> str:
    raw = os.environ.get("ROBOT_MAP_DIR", "").strip()
    if raw:
        return os.path.realpath(os.path.expanduser(raw))
    return os.path.realpath(os.path.join(xiaoxin_ws_root(), "maps"))


def log_dir() -> str:
    return os.path.realpath(
        os.path.expanduser(
            os.environ.get("ROBOT_LOG_DIR", os.path.join(_home(), "ros_log"))
        )
    )


def bag_dir() -> str:
    """Rosbag / bridge logs; defaults to ROBOT_LOG_DIR."""
    return os.path.realpath(
        os.path.expanduser(
            os.environ.get("ROBOT_BAG_DIR", os.environ.get("ROBOT_LOG_DIR", os.path.join(_home(), "ros_log")))
        )
    )


def state_dir() -> str:
    """Pose JSON, docking latch, relocalization lock, etc."""
    raw = os.environ.get("ROBOT_STATE_DIR", "").strip()
    if raw:
        return os.path.realpath(os.path.expanduser(raw))
    return os.path.realpath(os.path.join(xiaoxin_ws_root(), "robot_state"))


def default_map_stem() -> str:
    return os.environ.get("ROBOT_DEFAULT_MAP_STEM", "myfloor3")


def default_map_prefix() -> str:
    """Map path without extension; shared by AMCL/map_server and mapping tools."""
    raw = os.environ.get("ROBOT_DEFAULT_MAP_PATH", "").strip()
    if raw:
        return os.path.splitext(os.path.expanduser(raw))[0]
    return os.path.join(map_dir(), default_map_stem())


def default_cartographer_map_prefix() -> str:
    """Backward-compatible alias for older callers."""
    return default_map_prefix()


def charge_latch_json_path() -> str:
    return os.path.join(state_dir(), "charge_connected_latch.json")
