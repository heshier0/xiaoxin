#!/usr/bin/env python3
# NavigationServer.py
import os
import time
import threading
import logging
import subprocess
import signal
import shutil
import json
from enum import Enum
from flask import Flask, request, jsonify, send_from_directory
from flask_cors import CORS

# ROS2 imports
import math
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from std_msgs.msg import Bool, String
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

# External module imports
from rclpy.executors import SingleThreadedExecutor
from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_share_directory

from robot_server.robot_navigator import BasicNavigator, TaskResult
from robot_server.navigation_task_manager import (
    NavigationTaskManager,
    depth_obstacle_status_error,
    is_near_docked_pose,
)
from robot_server.slam_process_manager import SlamProcessManager
from robot_server.static_map_checker import StaticMapReachabilityChecker
from robot_server.bag_recorder import BagRecorder
from robot_server.navigation_data_health import NavigationDataHealth

from slam_control.site_paths import bag_dir, map_dir, state_dir, log_dir
from slam_control.recent_retrace import RecentForwardTrail


# --- 状态枚举定义 ---
class RobotState(Enum):
    IDLE = "IDLE"                   # 空闲
    WAITING_NAV2 = "WAITING_NAV2"   # 等待Nav2激活
    NAVIGATING = "NAVIGATING"       # 导航中
    DOCKING = "DOCKING"             # 对接中
    CHARGING = "CHARGING"           # 充电中
    LEAVING_CHARGER = "LEAVE_CHARGER" # 正在离开充电桩
    CANCELLING = "CANCELLING"       # 正在取消任务
    ERROR = "ERROR"                 # 错误状态

# --- 配置与日志（目录默认见 slam_control/config/robot_site.env.sh）---
_MAP = map_dir()
MAP_BASE_DIR = _MAP if _MAP.endswith(os.sep) else _MAP + os.sep
MAP_SYNC_SUFFIXES = ('.yaml', '.pgm', '.pbstream', '.json')
BAG_BASE_DIR = bag_dir()
LOG_BASE_DIR = log_dir()
_STATE = state_dir()
RELOCALIZATION_LOCK_FILE = os.path.join(_STATE, "manual_relocalization_required.lock")
TRUSTED_POSE_FILE = os.path.join(_STATE, "last_trusted_pose.json")

logging.basicConfig(
    level=logging.INFO,
    format='[%(asctime)s] [%(levelname)s] [%(threadName)s] %(message)s',
    datefmt='%Y-%m-%d %H:%M:%S',
    force=True
)
logger = logging.getLogger("NavigationServer")
NAVIGATION_BUILD_ID = "xiaoxin-nav-v2-20261110-retrace-recovery"
logger.propagate = True # 确保日志向上层传播


def _scan_validated_relocalization_status_ok(
        status, min_score, nontrivial_min_score, max_correction_distance,
        max_correction_yaw, min_score_improvement, negligible_distance,
        negligible_yaw):
    try:
        score = float(status['score'])
        origin_score = float(status['origin_score'])
        correction_distance = float(status['correction_distance'])
        correction_yaw = float(status['correction_yaw'])
    except (KeyError, TypeError, ValueError):
        return False
    return (
        status.get('accepted') is True and
        all(math.isfinite(value) for value in (
            score, origin_score, correction_distance, correction_yaw)) and
        score >= float(min_score) and
        0.0 <= correction_distance <= float(max_correction_distance) and
        0.0 <= correction_yaw <= float(max_correction_yaw) and
        (
            (
                correction_distance <= float(negligible_distance) and
                correction_yaw <= float(negligible_yaw)
            ) or (
                score >= float(nontrivial_min_score) and
                score - origin_score >= float(min_score_improvement)
            )
        )
    )


def _default_go_home_behavior_tree():
    try:
        return os.path.join(
            get_package_share_directory('slam_control'),
            'behavior_trees',
            'go_home.xml')
    except Exception:
        return ''

def _env_flag(name, default='false'):
    return os.environ.get(name, default).strip().lower() in {'1', 'true', 'yes', 'on'}


REQUIRE_DEPTH_OBSTACLES = _env_flag("ROBOT_REQUIRE_DEPTH_OBSTACLES", "false")
RECORD_RAW_DEPTH_POINTS = _env_flag("ROBOT_RECORD_RAW_DEPTH_POINTS", "false")
DEPTH_SANITY_FRONT_CORRIDOR_MAX_POINTS = int(os.environ.get(
    "ROBOT_DEPTH_SANITY_FRONT_CORRIDOR_MAX_POINTS", "3"))
DEPTH_SANITY_CLOSEST_X_MIN = float(os.environ.get(
    "ROBOT_DEPTH_SANITY_CLOSEST_X_MIN", "0.80"))
DEPTH_SANITY_REQUIRE_CLEAR_ON_START = _env_flag(
    "ROBOT_DEPTH_SANITY_REQUIRE_CLEAR_ON_START", "false")
DEPTH_STATUS_MAX_AGE = float(os.environ.get("ROBOT_DEPTH_STATUS_MAX_AGE", "10.0"))

QUEUE_START_SKIP_DISTANCE = float(os.environ.get("ROBOT_QUEUE_START_SKIP_DISTANCE", "0.60"))
QUEUE_HEADING_MIN_SEGMENT = float(os.environ.get("ROBOT_QUEUE_HEADING_MIN_SEGMENT", "0.10"))
QUEUE_HOME_PROXIMITY_DISTANCE = float(os.environ.get("ROBOT_QUEUE_HOME_PROXIMITY_DISTANCE", "0.45"))
QUEUE_HOME_YAW_TOLERANCE = float(os.environ.get("ROBOT_QUEUE_HOME_YAW_TOLERANCE", "0.75"))
QUEUE_HOME_LANDING_TOLERANCE = float(os.environ.get("ROBOT_QUEUE_HOME_LANDING_TOLERANCE", "0.25"))
QUEUE_HOME_LANDING_SKIP_YAW = _env_flag("ROBOT_QUEUE_HOME_LANDING_SKIP_YAW", "false")
QUEUE_HOME_LANDING_SKIP_ANCHOR = _env_flag("ROBOT_QUEUE_HOME_LANDING_SKIP_ANCHOR", "true")
QUEUE_HOME_LANDING_SKIP_FINAL_REFINE = _env_flag(
    "ROBOT_QUEUE_HOME_LANDING_SKIP_FINAL_REFINE", "true")
QUEUE_DEPARTURE_ENABLED = _env_flag("ROBOT_QUEUE_DEPARTURE_ENABLED", "false")
QUEUE_DEPARTURE_DISTANCE = float(os.environ.get("ROBOT_QUEUE_DEPARTURE_DISTANCE", "0.45"))
QUEUE_DEPARTURE_MIN_DISTANCE = float(os.environ.get("ROBOT_QUEUE_DEPARTURE_MIN_DISTANCE", "0.15"))
QUEUE_FINAL_REFINE_DISTANCE = float(os.environ.get("ROBOT_QUEUE_FINAL_REFINE_DISTANCE", "0.05"))
QUEUE_FINAL_REFINE_YAW_ERROR = float(os.environ.get("ROBOT_QUEUE_FINAL_REFINE_YAW_ERROR", "0.12"))
QUEUE_SEGMENT_REFINE_ENABLED = _env_flag("ROBOT_QUEUE_SEGMENT_REFINE_ENABLED", "false")
QUEUE_SEGMENT_REFINE_DISTANCE = float(os.environ.get("ROBOT_QUEUE_SEGMENT_REFINE_DISTANCE", "0.30"))
QUEUE_SEGMENT_REFINE_YAW_ERROR = float(os.environ.get("ROBOT_QUEUE_SEGMENT_REFINE_YAW_ERROR", "0.30"))
QUEUE_SEGMENT_REFINE_TIMEOUT = float(os.environ.get("ROBOT_QUEUE_SEGMENT_REFINE_TIMEOUT", "18.0"))
QUEUE_SEGMENT_SETTLE_SEC = float(os.environ.get("ROBOT_QUEUE_SEGMENT_SETTLE_SEC", "1.2"))
QUEUE_SEGMENT_ACTION_IDLE_TIMEOUT = float(os.environ.get("ROBOT_QUEUE_SEGMENT_ACTION_IDLE_TIMEOUT", "3.0"))
QUEUE_SEGMENT_MAX_ATTEMPTS = int(os.environ.get("ROBOT_QUEUE_SEGMENT_MAX_ATTEMPTS", "3"))
QUEUE_TF_RECOVERY_TIMEOUT_SEC = float(
    os.environ.get("ROBOT_QUEUE_TF_RECOVERY_TIMEOUT_SEC", "5.0"))
QUEUE_TF_RECOVERY_HEALTHY_SAMPLES = int(
    os.environ.get("ROBOT_QUEUE_TF_RECOVERY_HEALTHY_SAMPLES", "3"))
QUEUE_SEGMENT_EARLY_FAILURE_RETRY_WINDOW = float(os.environ.get("ROBOT_QUEUE_SEGMENT_EARLY_FAILURE_RETRY_WINDOW", "3.0"))
QUEUE_SEGMENT_RETRY_DELAY = float(os.environ.get("ROBOT_QUEUE_SEGMENT_RETRY_DELAY", "1.5"))
# Queue segment finalize: aligned with Nav2 (~0.15m) and cmd_vel yaw settle in logs.
QUEUE_SEGMENT_ARRIVAL_TOLERANCE = float(os.environ.get("ROBOT_QUEUE_SEGMENT_ARRIVAL_TOLERANCE", "0.25"))
QUEUE_SEGMENT_FINALIZE_ENABLED = _env_flag("ROBOT_QUEUE_SEGMENT_FINALIZE_ENABLED", "true")
QUEUE_SEGMENT_FINAL_YAW_TOLERANCE = float(os.environ.get("ROBOT_QUEUE_SEGMENT_FINAL_YAW_TOLERANCE", "0.12"))
QUEUE_SEGMENT_FINAL_TIMEOUT = float(os.environ.get("ROBOT_QUEUE_SEGMENT_FINAL_TIMEOUT", "40.0"))
QUEUE_SEGMENT_FINAL_STABLE_HOLD = float(os.environ.get("ROBOT_QUEUE_SEGMENT_FINAL_STABLE_HOLD", "0.4"))
QUEUE_SEGMENT_XY_FAIL_TOLERANCE = float(os.environ.get("ROBOT_QUEUE_SEGMENT_XY_FAIL_TOLERANCE", "0.80"))
QUEUE_FINAL_ALIGN_MIN_SPEED = float(os.environ.get("ROBOT_QUEUE_FINAL_ALIGN_MIN_SPEED", "0.067"))
QUEUE_FINAL_ALIGN_MAX_SPEED = float(os.environ.get("ROBOT_QUEUE_FINAL_ALIGN_MAX_SPEED", "0.33"))
QUEUE_FINAL_DIRECT_YAW_GAIN = float(os.environ.get("ROBOT_QUEUE_FINAL_DIRECT_YAW_GAIN", "0.42"))
QUEUE_FINAL_ALIGN_EXPECTED_SPEED = float(os.environ.get("ROBOT_QUEUE_FINAL_ALIGN_EXPECTED_SPEED", "0.20"))
QUEUE_FINAL_ALIGN_TIMEOUT_MARGIN = float(os.environ.get("ROBOT_QUEUE_FINAL_ALIGN_TIMEOUT_MARGIN", "5.0"))
QUEUE_FINAL_ALIGN_MAX_TIMEOUT = float(os.environ.get("ROBOT_QUEUE_FINAL_ALIGN_MAX_TIMEOUT", "24.0"))
QUEUE_SEGMENT_NAV_ARRIVAL_VERIFY = _env_flag("ROBOT_QUEUE_SEGMENT_NAV_ARRIVAL_VERIFY", "true")
QUEUE_SEGMENT_ANCHOR_ENABLED = _env_flag("ROBOT_QUEUE_SEGMENT_ANCHOR_ENABLED", "true")
POST_GOAL_SELF_LOCALIZATION_ENABLED = _env_flag("ROBOT_POST_GOAL_SELF_LOCALIZATION_ENABLED", "false")
POST_GOAL_SELF_LOCALIZATION_TIMEOUT = float(os.environ.get("ROBOT_POST_GOAL_SELF_LOCALIZATION_TIMEOUT", "5.0"))
POST_GOAL_SELF_LOCALIZATION_STABLE_SEC = float(os.environ.get("ROBOT_POST_GOAL_SELF_LOCALIZATION_STABLE_SEC", "0.4"))
POST_GOAL_SELF_LOCALIZATION_MIN_SCORE = float(os.environ.get("ROBOT_POST_GOAL_SELF_LOCALIZATION_MIN_SCORE", "0.62"))
POST_GOAL_SELF_LOCALIZATION_NONTRIVIAL_MIN_SCORE = float(os.environ.get("ROBOT_POST_GOAL_SELF_LOCALIZATION_NONTRIVIAL_MIN_SCORE", "0.65"))
POST_GOAL_SELF_LOCALIZATION_MAX_CORRECTION_DISTANCE = float(os.environ.get("ROBOT_POST_GOAL_SELF_LOCALIZATION_MAX_CORRECTION_DISTANCE", "0.50"))
POST_GOAL_SELF_LOCALIZATION_MAX_CORRECTION_YAW = float(os.environ.get("ROBOT_POST_GOAL_SELF_LOCALIZATION_MAX_CORRECTION_YAW", "0.30"))
MANUAL_RELOCALIZATION_MIN_CANDIDATE_SCORE = float(os.environ.get("ROBOT_MANUAL_RELOCALIZATION_MIN_CANDIDATE_SCORE", "0.52"))
MANUAL_RELOCALIZATION_STRICT_SCORE = float(os.environ.get("ROBOT_MANUAL_RELOCALIZATION_STRICT_SCORE", "0.60"))
MANUAL_RELOCALIZATION_MAX_CORRECTION_DISTANCE = float(os.environ.get("ROBOT_MANUAL_RELOCALIZATION_MAX_CORRECTION_DISTANCE", "1.00"))
MANUAL_RELOCALIZATION_MAX_CORRECTION_YAW = float(os.environ.get("ROBOT_MANUAL_RELOCALIZATION_MAX_CORRECTION_YAW", "0.70"))
SOFT_DRIFT_GRACE_SEC = float(os.environ.get("ROBOT_SOFT_DRIFT_GRACE_SEC", "2.0"))
SOFT_DRIFT_HEALTHY_SAMPLES = int(os.environ.get("ROBOT_SOFT_DRIFT_HEALTHY_SAMPLES", "2"))
POST_GOAL_SELF_LOCALIZATION_MIN_SCORE_IMPROVEMENT = float(os.environ.get("ROBOT_POST_GOAL_SELF_LOCALIZATION_MIN_SCORE_IMPROVEMENT", "0.03"))
POST_GOAL_SELF_LOCALIZATION_NEGLIGIBLE_DISTANCE = float(os.environ.get("ROBOT_POST_GOAL_SELF_LOCALIZATION_NEGLIGIBLE_DISTANCE", "0.08"))
POST_GOAL_SELF_LOCALIZATION_NEGLIGIBLE_YAW = float(os.environ.get("ROBOT_POST_GOAL_SELF_LOCALIZATION_NEGLIGIBLE_YAW", "0.05"))
QUEUE_START_MAX_GOAL_DISTANCE = float(os.environ.get("ROBOT_QUEUE_START_MAX_GOAL_DISTANCE", "1.20"))
QUEUE_START_GOAL_DISTANCE_WARN_ONLY = _env_flag("ROBOT_QUEUE_START_GOAL_DISTANCE_WARN_ONLY", "true")
QUEUE_STUCK_RECOVERY_ENABLED = _env_flag("ROBOT_QUEUE_STUCK_RECOVERY_ENABLED", "true")
QUEUE_STUCK_TIMEOUT = float(os.environ.get("ROBOT_QUEUE_STUCK_TIMEOUT", "8.0"))
QUEUE_STUCK_MIN_MOVE = float(os.environ.get("ROBOT_QUEUE_STUCK_MIN_MOVE", "0.025"))
QUEUE_STUCK_MIN_YAW = float(os.environ.get("ROBOT_QUEUE_STUCK_MIN_YAW", "0.05"))
QUEUE_STUCK_GOAL_DISTANCE_SKIP = float(os.environ.get("ROBOT_QUEUE_STUCK_GOAL_DISTANCE_SKIP", "0.35"))
QUEUE_STUCK_MAX_RECOVERIES = int(os.environ.get("ROBOT_QUEUE_STUCK_MAX_RECOVERIES", "4"))
QUEUE_STUCK_SPIN_DIST = float(os.environ.get("ROBOT_QUEUE_STUCK_SPIN_DIST", "0.18"))
QUEUE_STUCK_SPIN_TIMEOUT = float(os.environ.get("ROBOT_QUEUE_STUCK_SPIN_TIMEOUT", "12.0"))
QUEUE_STUCK_BACKUP_ENABLED = _env_flag("ROBOT_QUEUE_STUCK_BACKUP_ENABLED", "false")
QUEUE_STUCK_BACKUP_DISTANCE = float(os.environ.get("ROBOT_QUEUE_STUCK_BACKUP_DISTANCE", "0.20"))
QUEUE_STUCK_BACKUP_SPEED = float(os.environ.get("ROBOT_QUEUE_STUCK_BACKUP_SPEED", "0.035"))
QUEUE_STUCK_BACKUP_TIMEOUT = float(os.environ.get("ROBOT_QUEUE_STUCK_BACKUP_TIMEOUT", "10.0"))
QUEUE_STUCK_DIRECT_BACKUP_ENABLED = _env_flag("ROBOT_QUEUE_STUCK_DIRECT_BACKUP_ENABLED", "false")
QUEUE_STUCK_BACKUP_REAR_X = float(os.environ.get("ROBOT_QUEUE_STUCK_BACKUP_REAR_X", "-0.24223"))
QUEUE_STUCK_BACKUP_FOOTPRINT_PADDING = float(
    os.environ.get("ROBOT_QUEUE_STUCK_BACKUP_FOOTPRINT_PADDING", "0.055"))
QUEUE_STUCK_BACKUP_SAFETY_MARGIN = float(
    os.environ.get("ROBOT_QUEUE_STUCK_BACKUP_SAFETY_MARGIN", "0.03"))
QUEUE_STUCK_BACKUP_SENSOR_MAX_AGE = float(
    os.environ.get("ROBOT_QUEUE_STUCK_BACKUP_SENSOR_MAX_AGE", "0.35"))
QUEUE_STUCK_BACKUP_PRECHECK_SAMPLES = int(
    os.environ.get("ROBOT_QUEUE_STUCK_BACKUP_PRECHECK_SAMPLES", "3"))
QUEUE_STUCK_SIDE_CLEARANCE_DEADBAND = float(os.environ.get("ROBOT_QUEUE_STUCK_SIDE_CLEARANCE_DEADBAND", "0.04"))
QUEUE_STUCK_SCAN_MAX_AGE = float(os.environ.get("ROBOT_QUEUE_STUCK_SCAN_MAX_AGE", "0.6"))
QUEUE_STUCK_LASER_OFFSET_X = float(os.environ.get("ROBOT_QUEUE_STUCK_LASER_OFFSET_X", "0.29374"))
QUEUE_STUCK_LASER_OFFSET_Y = float(os.environ.get("ROBOT_QUEUE_STUCK_LASER_OFFSET_Y", "-0.003"))
QUEUE_STUCK_LASER_YAW = float(os.environ.get("ROBOT_QUEUE_STUCK_LASER_YAW", "0.0"))
QUEUE_STUCK_LASER_FLIP_Y = _env_flag("ROBOT_QUEUE_STUCK_LASER_FLIP_Y", "true")
QUEUE_OBSTACLE_STATE_MACHINE_ENABLED = _env_flag(
    "ROBOT_QUEUE_OBSTACLE_STATE_MACHINE_ENABLED", "true")
QUEUE_OBSTACLE_REPLAN_DISTANCE = float(os.environ.get(
    "ROBOT_QUEUE_OBSTACLE_REPLAN_DISTANCE", "1.80"))
QUEUE_OBSTACLE_EMERGENCY_DISTANCE = float(os.environ.get(
    "ROBOT_QUEUE_OBSTACLE_EMERGENCY_DISTANCE", "0.65"))
QUEUE_OBSTACLE_FRONT_HALF_WIDTH = float(os.environ.get(
    "ROBOT_QUEUE_OBSTACLE_FRONT_HALF_WIDTH", "0.22"))
QUEUE_OBSTACLE_FAR_PERSIST_SEC = float(os.environ.get(
    "ROBOT_QUEUE_OBSTACLE_FAR_PERSIST_SEC", "0.8"))
QUEUE_OBSTACLE_REPLAN_COOLDOWN_SEC = float(os.environ.get(
    "ROBOT_QUEUE_OBSTACLE_REPLAN_COOLDOWN_SEC", "5.0"))
QUEUE_OBSTACLE_DYNAMIC_WAIT_SEC = float(os.environ.get(
    "ROBOT_QUEUE_OBSTACLE_DYNAMIC_WAIT_SEC", "2.5"))
QUEUE_OBSTACLE_CLEAR_SAMPLES = int(os.environ.get(
    "ROBOT_QUEUE_OBSTACLE_CLEAR_SAMPLES", "3"))
QUEUE_OBSTACLE_PROBE_YAW = float(os.environ.get(
    "ROBOT_QUEUE_OBSTACLE_PROBE_YAW", str(math.pi / 2.0)))
QUEUE_OBSTACLE_PROBE_SETTLE_SEC = float(os.environ.get(
    "ROBOT_QUEUE_OBSTACLE_PROBE_SETTLE_SEC", "0.8"))
QUEUE_OBSTACLE_BLOCKED_REPLAN_PERIOD_SEC = float(os.environ.get(
    "ROBOT_QUEUE_OBSTACLE_BLOCKED_REPLAN_PERIOD_SEC", "1.5"))
QUEUE_CONTINUE_ON_SEGMENT_FAILURE = _env_flag("ROBOT_QUEUE_CONTINUE_ON_SEGMENT_FAILURE", "true")
QUEUE_MAX_CONSECUTIVE_FAILURES = int(os.environ.get("ROBOT_QUEUE_MAX_CONSECUTIVE_FAILURES", "2"))
QUEUE_DOORWAY_DIAG_ENABLED = _env_flag("ROBOT_QUEUE_DOORWAY_DIAG_ENABLED", "true")
QUEUE_DIAG_HALF_WIDTH = float(os.environ.get("ROBOT_QUEUE_DIAG_HALF_WIDTH", "0.297805"))
QUEUE_NAV2_FAILURE_RECOVERY_ENABLED = _env_flag("ROBOT_QUEUE_NAV2_FAILURE_RECOVERY_ENABLED", "true")
QUEUE_NAV2_FAILURE_MAX_RECOVERIES = int(os.environ.get("ROBOT_QUEUE_NAV2_FAILURE_MAX_RECOVERIES", "2"))
QUEUE_NAV2_FAILURE_MIN_ELAPSED = float(os.environ.get("ROBOT_QUEUE_NAV2_FAILURE_MIN_ELAPSED", "8.0"))
QUEUE_DOORWAY_CENTERING_ENABLED = _env_flag("ROBOT_QUEUE_DOORWAY_CENTERING_ENABLED", "true")
QUEUE_DOORWAY_CENTERING_MAX_ATTEMPTS = int(os.environ.get("ROBOT_QUEUE_DOORWAY_CENTERING_MAX_ATTEMPTS", "2"))
QUEUE_DOORWAY_CENTERING_DURATION = float(os.environ.get("ROBOT_QUEUE_DOORWAY_CENTERING_DURATION", "3.2"))
QUEUE_DOORWAY_CENTERING_SPEED = float(os.environ.get("ROBOT_QUEUE_DOORWAY_CENTERING_SPEED", "0.15"))
QUEUE_DOORWAY_CENTERING_MIN_FRONT = float(os.environ.get("ROBOT_QUEUE_DOORWAY_CENTERING_MIN_FRONT", "0.42"))
QUEUE_DOORWAY_CENTERING_MIN_SIDE = float(os.environ.get("ROBOT_QUEUE_DOORWAY_CENTERING_MIN_SIDE", "0.24"))
QUEUE_DOORWAY_CENTERING_SIDE_GAIN = float(os.environ.get("ROBOT_QUEUE_DOORWAY_CENTERING_SIDE_GAIN", "0.75"))
QUEUE_DOORWAY_CENTERING_YAW_GAIN = float(os.environ.get("ROBOT_QUEUE_DOORWAY_CENTERING_YAW_GAIN", "0.30"))
QUEUE_DOORWAY_CENTERING_MAX_WZ = float(os.environ.get("ROBOT_QUEUE_DOORWAY_CENTERING_MAX_WZ", "0.30"))
QUEUE_DOORWAY_CENTERING_MIN_MOVE = float(os.environ.get("ROBOT_QUEUE_DOORWAY_CENTERING_MIN_MOVE", "0.12"))
SINGLE_STRUCTURED_NAV_ENABLED = _env_flag("ROBOT_SINGLE_STRUCTURED_NAV_ENABLED", "false")
SINGLE_NARROW_CLEARANCE_THRESHOLD = float(os.environ.get("ROBOT_SINGLE_NARROW_CLEARANCE_THRESHOLD", "0.50"))
SINGLE_NARROW_MIN_SEGMENT_LENGTH = float(os.environ.get("ROBOT_SINGLE_NARROW_MIN_SEGMENT_LENGTH", "0.45"))
SINGLE_NARROW_SEGMENT_MERGE_GAP = float(os.environ.get("ROBOT_SINGLE_NARROW_SEGMENT_MERGE_GAP", "0.45"))
SINGLE_NARROW_ENTRY_OFFSET = float(os.environ.get("ROBOT_SINGLE_NARROW_ENTRY_OFFSET", "0.55"))
SINGLE_NARROW_EXIT_OFFSET = float(os.environ.get("ROBOT_SINGLE_NARROW_EXIT_OFFSET", "0.60"))
SINGLE_NARROW_SAMPLE_STEP = float(os.environ.get("ROBOT_SINGLE_NARROW_SAMPLE_STEP", "0.08"))
SINGLE_NARROW_MIN_SUBGOAL_SPACING = float(os.environ.get("ROBOT_SINGLE_NARROW_MIN_SUBGOAL_SPACING", "0.35"))
SINGLE_FINAL_YAW_TOLERANCE = float(os.environ.get("ROBOT_SINGLE_FINAL_YAW_TOLERANCE", "0.08"))
SINGLE_FINAL_REFINE_DISTANCE = float(os.environ.get("ROBOT_SINGLE_FINAL_REFINE_DISTANCE", "0.05"))
SINGLE_FINAL_ACCEPT_DISTANCE = float(os.environ.get("ROBOT_SINGLE_FINAL_ACCEPT_DISTANCE", "0.14"))
SINGLE_FINAL_YAW_ALIGN_DISTANCE = float(os.environ.get("ROBOT_SINGLE_FINAL_YAW_ALIGN_DISTANCE", "0.14"))
SINGLE_FINAL_REFINE_TIMEOUT = float(os.environ.get("ROBOT_SINGLE_FINAL_REFINE_TIMEOUT", "120.0"))
SINGLE_FINAL_STABLE_HOLD_SEC = float(os.environ.get("ROBOT_SINGLE_FINAL_STABLE_HOLD_SEC", "0.6"))
SINGLE_FINAL_YAW_DEADBAND = float(os.environ.get("ROBOT_SINGLE_FINAL_YAW_DEADBAND", "0.03"))
SINGLE_FINAL_MIN_SPIN_DELTA = float(os.environ.get("ROBOT_SINGLE_FINAL_MIN_SPIN_DELTA", "0.10"))
SINGLE_APPROACH_BEARING_ENABLED = _env_flag("ROBOT_SINGLE_APPROACH_BEARING_ENABLED", "false")
# Final tag orientation is converged by low-rate cmd_vel by default. Nav2 Spin is optional only.
SINGLE_FINAL_USE_NAV2_SPIN = _env_flag("ROBOT_SINGLE_FINAL_USE_NAV2_SPIN", "false")
SINGLE_FINAL_ALIGN_MIN_SPEED = float(os.environ.get("ROBOT_SINGLE_FINAL_ALIGN_MIN_SPEED", "0.067"))
SINGLE_FINAL_ALIGN_MAX_SPEED = float(os.environ.get("ROBOT_SINGLE_FINAL_ALIGN_MAX_SPEED", "0.33"))
SINGLE_FINAL_DIRECT_YAW_GAIN = float(os.environ.get("ROBOT_SINGLE_FINAL_DIRECT_YAW_GAIN", "0.42"))
SINGLE_FINAL_NAV_WAIT_TIMEOUT = float(os.environ.get("ROBOT_SINGLE_FINAL_NAV_WAIT_TIMEOUT", "120.0"))
DIRECT_CMD_TOPIC = os.environ.get("ROBOT_DIRECT_CMD_TOPIC", "/cmd_vel_alignment")
if DIRECT_CMD_TOPIC in {"cmd_vel_nav", "/cmd_vel_nav"}:
    DIRECT_CMD_TOPIC = "/cmd_vel_alignment"
DOCK_DIRECT_CMD_TOPIC = os.environ.get("ROBOT_DOCK_DIRECT_CMD_TOPIC", "/cmd_vel")
POST_GOAL_REFINE_ENABLED = _env_flag("ROBOT_POST_GOAL_REFINE_ENABLED", "true")
# 当前现场 tag_0 theta 表示充电桩朝向，机器人底盘启动姿态需要反转 pi。
STARTUP_DOCK_REVERSE_YAW = _env_flag("ROBOT_STARTUP_DOCK_REVERSE_YAW", "true")
STARTUP_DOCK_FORWARD_OFFSET = float(os.environ.get("ROBOT_STARTUP_DOCK_FORWARD_OFFSET", "-0.27"))
STARTUP_DOCK_LATERAL_OFFSET = float(os.environ.get("ROBOT_STARTUP_DOCK_LATERAL_OFFSET", "-0.045"))
BOOT_INITIAL_POSE_SUB_TIMEOUT_SEC = float(os.environ.get("ROBOT_BOOT_INITIAL_POSE_SUB_TIMEOUT_SEC", "30.0"))
BOOT_INITIAL_POSE_SETTLE_SEC = float(os.environ.get("ROBOT_BOOT_INITIAL_POSE_SETTLE_SEC", "3.0"))
STARTUP_LOCALIZATION_CONFIG = os.environ.get(
    "ROBOT_STARTUP_LOCALIZATION_CONFIG", "m10p_2d_localization.lua")
NAVIGATION_LOCALIZATION_CONFIG = os.environ.get(
    "ROBOT_NAVIGATION_LOCALIZATION_CONFIG", "m10p_2d_localization.lua")
GLOBAL_LOCALIZATION_CONFIG = os.environ.get(
    "ROBOT_GLOBAL_LOCALIZATION_CONFIG", "m10p_2d_localization_global.lua")
AUTO_GLOBAL_RELOCALIZATION_ENABLED = _env_flag(
    "ROBOT_AUTO_GLOBAL_RELOCALIZATION_ENABLED", "true")
AUTO_GLOBAL_RELOCALIZATION_MIN_SCORE = max(
    0.72,
    float(os.environ.get(
        "ROBOT_AUTO_GLOBAL_RELOCALIZATION_MIN_SCORE", "0.72")))
TRUSTED_POSE_PERSIST_PERIOD_SEC = max(
    1.0,
    float(os.environ.get(
        "ROBOT_TRUSTED_POSE_PERSIST_PERIOD_SEC", "2.0")))
AUTO_SWITCH_TO_NAVIGATION_LOCALIZATION = _env_flag("ROBOT_AUTO_SWITCH_TO_NAVIGATION_LOCALIZATION", "true")
LOCALIZATION_SWITCH_READY_TIMEOUT_SEC = float(os.environ.get("ROBOT_LOCALIZATION_SWITCH_READY_TIMEOUT_SEC", "45.0"))
STARTUP_RELOCALIZATION_PROBE_TIMEOUT_SEC = max(
    8.0,
    float(os.environ.get(
        "ROBOT_STARTUP_RELOCALIZATION_PROBE_TIMEOUT_SEC", "8.0")))
STARTUP_RELOCALIZATION_PROBE_MAX_ATTEMPTS = max(
    1,
    int(os.environ.get(
        "ROBOT_STARTUP_RELOCALIZATION_PROBE_MAX_ATTEMPTS", "4")))
STARTUP_RELOCALIZATION_PROBE_RETRY_COOLDOWN_SEC = max(
    1.0,
    float(os.environ.get(
        "ROBOT_STARTUP_RELOCALIZATION_PROBE_RETRY_COOLDOWN_SEC", "3.0")))
SEEDED_RELOCALIZATION_MIN_ORIGIN_SCORE = max(
    0.50,
    float(os.environ.get(
        "ROBOT_SEEDED_RELOCALIZATION_MIN_ORIGIN_SCORE", "0.50")))
# Production rule: the robot is powered on while physically seated on the
# calibrated charging dock. Startup therefore verifies that fixed seed instead
# of allowing one large scan-matcher correction to redefine the robot pose.
STARTUP_DOCK_STRICT_ORIGIN_SCORE = max(
    0.48, float(os.environ.get(
        "ROBOT_STARTUP_DOCK_STRICT_ORIGIN_SCORE", "0.50")))
STARTUP_DOCK_RELAXED_ORIGIN_SCORE = max(
    0.40, min(STARTUP_DOCK_STRICT_ORIGIN_SCORE, float(os.environ.get(
        "ROBOT_STARTUP_DOCK_RELAXED_ORIGIN_SCORE", "0.46"))))
STARTUP_DOCK_MIN_MATCH_SCORE = max(
    0.40, float(os.environ.get(
        "ROBOT_STARTUP_DOCK_MIN_MATCH_SCORE", "0.56")))
STARTUP_DOCK_CONSENSUS_SAMPLES = max(
    2, int(os.environ.get("ROBOT_STARTUP_DOCK_CONSENSUS_SAMPLES", "3")))
STARTUP_DOCK_MAX_SCORE_SPREAD = max(
    0.01, float(os.environ.get("ROBOT_STARTUP_DOCK_MAX_SCORE_SPREAD", "0.10")))
STARTUP_DOCK_CANDIDATE_MIN_SCORE = max(
    STARTUP_DOCK_MIN_MATCH_SCORE, float(os.environ.get(
        "ROBOT_STARTUP_DOCK_CANDIDATE_MIN_SCORE", "0.65")))
STARTUP_DOCK_CANDIDATE_MIN_SCORE_IMPROVEMENT = max(
    0.0, float(os.environ.get(
        "ROBOT_STARTUP_DOCK_CANDIDATE_MIN_SCORE_IMPROVEMENT", "0.15")))
STARTUP_DOCK_CANDIDATE_MAX_CORRECTION_DISTANCE = max(
    0.10, float(os.environ.get(
        "ROBOT_STARTUP_DOCK_CANDIDATE_MAX_CORRECTION_DISTANCE", "0.50")))
STARTUP_DOCK_CANDIDATE_MAX_CORRECTION_YAW = max(
    0.05, float(os.environ.get(
        "ROBOT_STARTUP_DOCK_CANDIDATE_MAX_CORRECTION_YAW", "0.20")))
STARTUP_DOCK_CANDIDATE_MAX_POSITION_SPREAD = max(
    0.01, float(os.environ.get(
        "ROBOT_STARTUP_DOCK_CANDIDATE_MAX_POSITION_SPREAD", "0.06")))
STARTUP_DOCK_CANDIDATE_MAX_YAW_SPREAD = max(
    0.01, float(os.environ.get(
        "ROBOT_STARTUP_DOCK_CANDIDATE_MAX_YAW_SPREAD", "0.06")))
STARTUP_DOCK_MAX_CANDIDATE_PROMOTIONS = max(
    1, int(os.environ.get(
        "ROBOT_STARTUP_DOCK_MAX_CANDIDATE_PROMOTIONS", "1")))
STARTUP_DOCK_POSE_TOLERANCE_M = max(
    0.03, float(os.environ.get("ROBOT_STARTUP_DOCK_POSE_TOLERANCE_M", "0.15")))
STARTUP_DOCK_YAW_TOLERANCE_RAD = max(
    0.03, float(os.environ.get("ROBOT_STARTUP_DOCK_YAW_TOLERANCE_RAD", "0.12")))
STARTUP_DOCK_STABLE_SEC = max(
    0.5, float(os.environ.get("ROBOT_STARTUP_DOCK_STABLE_SEC", "1.5")))
STARTUP_DOCK_MAX_LINEAR_SPEED_MPS = max(
    0.005, float(os.environ.get("ROBOT_STARTUP_DOCK_MAX_LINEAR_SPEED_MPS", "0.03")))
STARTUP_DOCK_MAX_ANGULAR_SPEED_RPS = max(
    0.01, float(os.environ.get("ROBOT_STARTUP_DOCK_MAX_ANGULAR_SPEED_RPS", "0.08")))
STARTUP_DOCK_CHARGE_SIGNAL_MAX_AGE_SEC = max(
    0.5, float(os.environ.get("ROBOT_STARTUP_DOCK_CHARGE_SIGNAL_MAX_AGE_SEC", "3.0")))
LOCALIZATION_DRIFT_STATUS_MAX_AGE_SEC = max(
    0.5, float(os.environ.get("ROBOT_LOCALIZATION_DRIFT_STATUS_MAX_AGE_SEC", "2.5")))
FINAL_ALIGNMENT_HEALTH_STABLE_SAMPLES = max(
    2, int(os.environ.get("ROBOT_FINAL_ALIGNMENT_HEALTH_STABLE_SAMPLES", "3")))
FINAL_ALIGNMENT_HEALTH_TIMEOUT_SEC = max(
    1.0, float(os.environ.get("ROBOT_FINAL_ALIGNMENT_HEALTH_TIMEOUT_SEC", "4.0")))
LOCALIZATION_SWITCH_SETTLE_SEC = float(os.environ.get("ROBOT_LOCALIZATION_SWITCH_SETTLE_SEC", "2.0"))
POSE_HEALTH_MAX_TF_AGE_SEC = float(os.environ.get("ROBOT_POSE_HEALTH_MAX_TF_AGE_SEC", "2.0"))
POSE_HEALTH_MAP_MARGIN_M = float(os.environ.get("ROBOT_POSE_HEALTH_MAP_MARGIN_M", "0.20"))
POSE_HEALTH_MAX_JUMP_M = float(os.environ.get("ROBOT_POSE_HEALTH_MAX_JUMP_M", "0.35"))
POSE_HEALTH_MAX_SPEED_MPS = float(os.environ.get("ROBOT_POSE_HEALTH_MAX_SPEED_MPS", "0.9"))
POSE_HEALTH_MAX_CONSECUTIVE_JUMPS = int(
    os.environ.get("ROBOT_POSE_HEALTH_MAX_CONSECUTIVE_JUMPS", "1"))
QUEUE_ODOM_MAP_FUSION_ENABLED = _env_flag("ROBOT_QUEUE_ODOM_MAP_FUSION_ENABLED", "false")
QUEUE_ODOM_MAP_DIVERGENCE_THRESHOLD_M = float(
    os.environ.get("ROBOT_QUEUE_ODOM_MAP_DIVERGENCE_THRESHOLD_M", "0.8"))
QUEUE_ODOM_MAP_FUSION_MIN_TRAVEL_M = float(
    os.environ.get("ROBOT_QUEUE_ODOM_MAP_FUSION_MIN_TRAVEL_M", "2.0"))
QUEUE_ODOM_MAP_FUSION_COOLDOWN_SEC = float(
    os.environ.get("ROBOT_QUEUE_ODOM_MAP_FUSION_COOLDOWN_SEC", "4.0"))
HOME_DOCK_POSITION_TOLERANCE = float(os.environ.get("ROBOT_HOME_DOCK_POSITION_TOLERANCE", "0.18"))
HOME_DOCK_YAW_TOLERANCE = float(os.environ.get("ROBOT_HOME_DOCK_YAW_TOLERANCE", "0.10"))
HOME_DOCK_LATERAL_TOLERANCE = float(os.environ.get("ROBOT_HOME_DOCK_LATERAL_TOLERANCE", "0.06"))
HOME_DOCK_LONGITUDINAL_TOLERANCE = float(os.environ.get("ROBOT_HOME_DOCK_LONGITUDINAL_TOLERANCE", "0.18"))
HOME_DOCK_REFINE_ATTEMPTS = int(os.environ.get("ROBOT_HOME_DOCK_REFINE_ATTEMPTS", "3"))
HOME_DOCK_REFINE_TIMEOUT = float(os.environ.get("ROBOT_HOME_DOCK_REFINE_TIMEOUT", "30.0"))
HOME_DOCK_DIRECT_ALIGN_TIMEOUT = float(os.environ.get("ROBOT_HOME_DOCK_DIRECT_ALIGN_TIMEOUT", "12.0"))
HOME_DOCK_DIRECT_ALIGN_MIN_SPEED = float(os.environ.get("ROBOT_HOME_DOCK_DIRECT_ALIGN_MIN_SPEED", "0.04"))
HOME_DOCK_DIRECT_ALIGN_MAX_SPEED = float(os.environ.get("ROBOT_HOME_DOCK_DIRECT_ALIGN_MAX_SPEED", "0.22"))
HOME_DOCK_DIRECT_CONTROL_RADIUS = float(os.environ.get("ROBOT_HOME_DOCK_DIRECT_CONTROL_RADIUS", "1.20"))
HOME_DOCK_BACK_IN_STANDOFF = float(os.environ.get("ROBOT_HOME_DOCK_BACK_IN_STANDOFF", "0.45"))
HOME_DOCK_BACK_IN_STANDOFF_TOLERANCE = float(
    os.environ.get("ROBOT_HOME_DOCK_BACK_IN_STANDOFF_TOLERANCE", "0.05"))
HOME_DOCK_BACK_IN_Y_TOLERANCE = float(os.environ.get("ROBOT_HOME_DOCK_BACK_IN_Y_TOLERANCE", "0.035"))
HOME_DOCK_BACK_IN_Y_RETRIM_TOLERANCE = float(
    os.environ.get("ROBOT_HOME_DOCK_BACK_IN_Y_RETRIM_TOLERANCE", "0.050"))
HOME_DOCK_BACK_IN_Y_DIRECT_STEP = float(os.environ.get("ROBOT_HOME_DOCK_BACK_IN_Y_DIRECT_STEP", "0.025"))
HOME_DOCK_BACK_IN_Y_DIRECT_MAX = float(os.environ.get("ROBOT_HOME_DOCK_BACK_IN_Y_DIRECT_MAX", "0.35"))
HOME_DOCK_BACK_IN_LINE_ALIGN_ATTEMPTS = int(
    os.environ.get("ROBOT_HOME_DOCK_BACK_IN_LINE_ALIGN_ATTEMPTS", "25"))
HOME_DOCK_APPROACH_ENABLED = _env_flag("ROBOT_HOME_DOCK_APPROACH_ENABLED", "true")
HOME_DOCK_APPROACH_DISTANCE = float(os.environ.get("ROBOT_HOME_DOCK_APPROACH_DISTANCE", "0.80"))
HOME_DOCK_FORWARD_DISTANCE = float(os.environ.get("ROBOT_HOME_DOCK_FORWARD_DISTANCE", "0.80"))
HOME_DOCK_FORWARD_SPEED = float(os.environ.get("ROBOT_HOME_DOCK_FORWARD_SPEED", "0.06"))
HOME_DOCK_FORWARD_TIMEOUT = float(os.environ.get("ROBOT_HOME_DOCK_FORWARD_TIMEOUT", "20.0"))
HOME_DOCK_APPROACH_TIMEOUT = float(os.environ.get("ROBOT_HOME_DOCK_APPROACH_TIMEOUT", "90.0"))
HOME_DOCK_FINAL_TIMEOUT = float(os.environ.get("ROBOT_HOME_DOCK_FINAL_TIMEOUT", "240.0"))
# 倒车前朝向验收。0.15 rad（约 8.6°）是 0.30 m 倒车、0.05 m 横向保护下的上限。
HOME_DOCK_BACK_IN_YAW_TOLERANCE = float(os.environ.get(
    "ROBOT_HOME_DOCK_BACK_IN_YAW_TOLERANCE", "0.15"))
HOME_DOCK_BACK_IN_ALIGN_TIMEOUT = float(os.environ.get("ROBOT_HOME_DOCK_BACK_IN_ALIGN_TIMEOUT", "30.0"))
HOME_DOCK_BACK_IN_ALIGN_MIN_SPEED = float(os.environ.get("ROBOT_HOME_DOCK_BACK_IN_ALIGN_MIN_SPEED", "0.025"))
HOME_DOCK_BACK_IN_ALIGN_MAX_SPEED = float(os.environ.get("ROBOT_HOME_DOCK_BACK_IN_ALIGN_MAX_SPEED", "0.12"))
HOME_DOCK_BACK_IN_DIRECT_TIMEOUT = float(
    os.environ.get("ROBOT_HOME_DOCK_BACK_IN_DIRECT_TIMEOUT", "8.0"))
HOME_DOCK_LASER_FALLBACK_ENABLED = _env_flag(
    "ROBOT_HOME_DOCK_LASER_FALLBACK_ENABLED", "true")
HOME_DOCK_LASER_REVERSE_SPEED = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_REVERSE_SPEED", "0.025"))
HOME_DOCK_LASER_MAX_REVERSE_DISTANCE = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_MAX_REVERSE_DISTANCE", "0.80"))
HOME_DOCK_LASER_REAR_CONTACT_OFFSET = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_REAR_CONTACT_OFFSET", "0.24223"))
HOME_DOCK_LASER_TAG_XY_TOLERANCE = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_TAG_XY_TOLERANCE", "0.035"))
HOME_DOCK_LASER_TAG_YAW_TOLERANCE = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_TAG_YAW_TOLERANCE", "0.040"))
HOME_DOCK_LASER_TAG_STEP = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_TAG_STEP", "0.20"))
HOME_DOCK_LASER_TAG_TIMEOUT = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_TAG_TIMEOUT", "180.0"))
HOME_DOCK_LASER_CONTACT_CREEP_DISTANCE = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_CONTACT_CREEP_DISTANCE", "0.05"))
HOME_DOCK_LASER_CONTACT_CREEP_SPEED = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_CONTACT_CREEP_SPEED", "0.01"))
HOME_DOCK_LASER_YAW_HOLD_GAIN = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_YAW_HOLD_GAIN", "0.35"))
HOME_DOCK_LASER_LATERAL_HOLD_GAIN = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_LATERAL_HOLD_GAIN", "0.60"))
HOME_DOCK_LASER_ANGULAR_MAX = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_ANGULAR_MAX", "0.05"))
HOME_DOCK_LASER_LATERAL_ABORT = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_LATERAL_ABORT", "0.05"))
HOME_DOCK_LASER_STALL_WINDOW_SEC = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_STALL_WINDOW_SEC", "2.0"))
HOME_DOCK_LASER_STALL_MIN_PROGRESS = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_STALL_MIN_PROGRESS", "0.01"))
HOME_DOCK_LASER_AMCL_MAX_AGE_SEC = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_AMCL_MAX_AGE_SEC", "1.0"))
HOME_DOCK_LASER_CHARGE_CONFIRM_SEC = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_CHARGE_CONFIRM_SEC", "1.0"))
GO_HOME_BEHAVIOR_TREE = os.environ.get(
    "ROBOT_GO_HOME_BEHAVIOR_TREE",
    _default_go_home_behavior_tree())
LEAVE_CHARGER_WAIT_SEC = float(os.environ.get("ROBOT_LEAVE_CHARGER_WAIT_SEC", "14.0"))
LEAVE_CHARGER_MAX_ATTEMPTS = int(os.environ.get("ROBOT_LEAVE_CHARGER_MAX_ATTEMPTS", "3"))
LEAVE_CHARGER_STABLE_SEC = float(os.environ.get("ROBOT_LEAVE_CHARGER_STABLE_SEC", "1.0"))
LEAVE_CHARGER_DISPLAY_SEC = float(os.environ.get("ROBOT_LEAVE_CHARGER_DISPLAY_SEC", "2.0"))
DOCK_CLEARANCE_YAW_TOLERANCE = float(os.environ.get(
    "ROBOT_DOCK_CLEARANCE_YAW_TOLERANCE", "1.10"))
DOCK_CLEARANCE_SPEED = float(os.environ.get("ROBOT_DOCK_CLEARANCE_SPEED", "0.10"))
DOCK_CLEARANCE_CHARGE_SIGNAL_MAX_AGE = float(os.environ.get(
    "ROBOT_DOCK_CLEARANCE_CHARGE_SIGNAL_MAX_AGE", "2.0"))
DOCK_CLEARANCE_MIN_DISTANCE = float(os.environ.get(
    "ROBOT_DOCK_CLEARANCE_MIN_DISTANCE", "0.20"))
DOCK_CLEARANCE_MAX_DISTANCE = float(os.environ.get(
    "ROBOT_DOCK_CLEARANCE_MAX_DISTANCE", "0.45"))

class DockingClient:
    """负责与 ArUco 回充控制器通信的 ROS 2 客户端。"""
    def __init__(self, node_name='docking_client'):
        self.node = Node(node_name)
        self.last_status = None
        self._last_status_time = 0.0
        self._lock = threading.Lock()

        self.node.create_subscription(String, '/auto_dock/state', self._status_cb, 10)
        self.start_client = self.node.create_client(Trigger, '/auto_dock/start')
        self.cancel_client = self.node.create_client(Trigger, '/auto_dock/cancel')
        self.leave_client = self.node.create_client(Trigger, '/auto_dock/leave')

    def _status_cb(self, msg: String):
        with self._lock:
            self.last_status = msg.data
            self._last_status_time = time.monotonic()

    def can_yield_motion(self):
        """状态心跳新鲜且对桩已结束时，才允许导航重新接管。"""
        with self._lock:
            return (self.last_status in {'IDLE', 'FAILED', 'CHARGING'} and
                    0.0 <= time.monotonic() - self._last_status_time <= 1.5)

    def get_status(self):
        with self._lock:
            return self.last_status

    @staticmethod
    def _call(client, timeout):
        deadline = time.monotonic() + max(0.0, timeout)
        if timeout <= 0 or not client.wait_for_service(timeout_sec=min(2.0, timeout)):
            return False
        if time.monotonic() >= deadline:
            return False
        future = client.call_async(Trigger.Request())
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        result = future.result() if future.done() else None
        return bool(result and result.success)

    def start_docking(self, timeout=10.0):
        return self._call(self.start_client, timeout)

    def cancel_docking(self, timeout=3.0):
        return self._call(self.cancel_client, timeout)

    def leave_charger(self, timeout=10.0):
        return self._call(self.leave_client, timeout)

class NavigationServer:
    def __init__(self, host='0.0.0.0', port=2333, debug=False):
        logger.info("Navigation build: %s", NAVIGATION_BUILD_ID)
        if not rclpy.ok():
            rclpy.init()
        self.host = host
        self.port = port
        self.debug = debug
        self.state_dir_path = _STATE
        self.app = Flask(__name__)
        CORS(self.app)
        
        if not debug:
            logging.getLogger('werkzeug').setLevel(logging.ERROR)

        # 线程安全的状态管理
        self._state_lock = threading.Lock()
        self._current_state = RobotState.IDLE
        
        self.navigator = BasicNavigator()
        self.navigation_manager = None
        self._bag_recorder = BagRecorder(
            BAG_BASE_DIR, raw_depth=RECORD_RAW_DEPTH_POINTS, logger=logger)
        self._motion_lock = threading.Lock()
        self._last_cmd_vel_time = 0.0
        self._last_cmd_vel = (0.0, 0.0)
        self._active_action_until = {}
        self._relocalization_condition = threading.Condition()
        self._relocalization_transaction_lock = threading.RLock()
        self._last_relocalization_started = None
        self._last_relocalization_status = None
        self._last_relocalization_diagnostic = None
        self._last_localization_failure_reason = None
        self._localization_source = 'fixed_dock_startup'
        self._relocalization_request_context = {}
        self._latest_relocalization_trajectory_id = -1
        self._charge_signal_lock = threading.Lock()
        self._charge_signal_active = None
        self._charge_signal_time = 0.0
        self._charge_contact_edge_time = 0.0
        # 现场只允许机器人从充电桩开机；即使 MCU 未重发接触信号，
        # 首个运动任务也必须先脱桩。
        self._dock_departure_pending = True
        self._odom_lock = threading.Lock()
        self._latest_odom = None
        self._latest_odom_time = 0.0
        self._retrace_trail = RecentForwardTrail()
        self._scan_lock = threading.Lock()
        self._last_scan = None
        self._last_scan_time = 0.0
        self._last_scan_monotonic = 0.0
        self._scan_generation = 0
        self._nav2_data_monitor = NavigationDataHealth()
        self.require_depth_obstacles = REQUIRE_DEPTH_OBSTACLES
        self._depth_status_lock = threading.Lock()
        self._depth_status = None
        self._depth_status_time = 0.0
        self._depth_pipeline_ready = None
        self._drift_status_lock = threading.Lock()
        self._drift_status = None
        self._drift_status_time = 0.0

        # 静态地图可达性检测器
        self.static_map_checker = StaticMapReachabilityChecker()
        self._static_map_lock = threading.Lock()
        self._static_map_received = False
        self._static_map_expected_generation = 0
        self._static_map_received_generation = None
        self._static_map_subscription = None

        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.navigator)
        self._executor_state_lock = threading.Lock()
        self._executor_started = False
        self._executor_failed = threading.Event()
        self._executor_failure_reason = None
        self._executor_failure_callback = None
        self._shutdown_requested = threading.Event()
        self.cmd_vel_pub = self.navigator.create_publisher(Twist, DIRECT_CMD_TOPIC, 10)
        self.raw_cmd_vel_pub = self.navigator.create_publisher(Twist, DOCK_DIRECT_CMD_TOPIC, 10)
        self.velocity_owner_pub = self.navigator.create_publisher(
            String, '/navigation/velocity_owner', 10)
        self.navigator.create_timer(0.1, self._publish_velocity_owner)
        self.docking_collision_bypass_pub = self.navigator.create_publisher(
            Bool, '/docking_collision_bypass', 10)
        self.depth_status_sub = self.navigator.create_subscription(
            String,
            '/depth_obstacle_filter/status',
            self._depth_status_callback,
            10)
        self.relocalization_status_sub = None
        self.localization_drift_status_sub = None
        if getattr(self, 'localization_backend', None) != 'amcl':
            self.relocalization_status_sub = self.navigator.create_subscription(
                String,
                '/cartographer/relocalization_status',
                self._relocalization_status_callback,
                10)
            self.localization_drift_status_sub = self.navigator.create_subscription(
                String,
                '/localization_drift_diagnostics',
                self._localization_drift_status_callback,
                10)
        self._docking_collision_bypass_active = False
        logger.info("Direct finalize cmd_vel publisher uses %s", DIRECT_CMD_TOPIC)
        logger.info("Go-home dock direct cmd_vel publisher uses %s", DOCK_DIRECT_CMD_TOPIC)
        self._setup_motion_state_subscriptions()
        self._setup_scan_subscription()
        
        # 订阅静态地图话题
        self._setup_static_map_subscription()

        try:
            self.docking_client = DockingClient()
            self.executor.add_node(self.docking_client.node)
        except Exception as e:
            logger.warning(f"Could not initialize DockingClient: {e}")
            self.docking_client = None

        # 启动一个后台线程专门负责全局 spin
        self.spin_thread = threading.Thread(
            target=self._global_ros_spin, 
            name="GlobalRosSpin", 
            daemon=True
        )

        # 日志穿透相关
        self.log_buffer = []
        self._log_lock = threading.Lock()
        self.max_log_count = 50
        self.queue_start_skip_distance = QUEUE_START_SKIP_DISTANCE
        self.queue_heading_min_segment = QUEUE_HEADING_MIN_SEGMENT
        self.queue_home_proximity_distance = QUEUE_HOME_PROXIMITY_DISTANCE
        self.queue_home_yaw_tolerance = QUEUE_HOME_YAW_TOLERANCE
        self.queue_home_landing_tolerance = max(0.02, QUEUE_HOME_LANDING_TOLERANCE)
        self.queue_home_landing_skip_yaw = QUEUE_HOME_LANDING_SKIP_YAW
        self.queue_home_landing_skip_anchor = QUEUE_HOME_LANDING_SKIP_ANCHOR
        self.queue_home_landing_skip_final_refine = QUEUE_HOME_LANDING_SKIP_FINAL_REFINE
        self.queue_departure_enabled = QUEUE_DEPARTURE_ENABLED
        self.queue_departure_distance = QUEUE_DEPARTURE_DISTANCE
        self.queue_departure_min_distance = QUEUE_DEPARTURE_MIN_DISTANCE
        self.queue_final_refine_distance = QUEUE_FINAL_REFINE_DISTANCE
        self.queue_final_refine_yaw_error = QUEUE_FINAL_REFINE_YAW_ERROR
        self.queue_segment_refine_enabled = QUEUE_SEGMENT_REFINE_ENABLED
        self.queue_segment_refine_distance = QUEUE_SEGMENT_REFINE_DISTANCE
        self.queue_segment_refine_yaw_error = QUEUE_SEGMENT_REFINE_YAW_ERROR
        self.queue_segment_refine_timeout = QUEUE_SEGMENT_REFINE_TIMEOUT
        self.queue_segment_settle_sec = QUEUE_SEGMENT_SETTLE_SEC
        self.queue_segment_action_idle_timeout = QUEUE_SEGMENT_ACTION_IDLE_TIMEOUT
        self.queue_segment_max_attempts = max(1, QUEUE_SEGMENT_MAX_ATTEMPTS)
        self.queue_tf_recovery_timeout_sec = max(0.5, QUEUE_TF_RECOVERY_TIMEOUT_SEC)
        self.queue_tf_recovery_healthy_samples = max(
            1, QUEUE_TF_RECOVERY_HEALTHY_SAMPLES)
        self.queue_segment_early_failure_retry_window = QUEUE_SEGMENT_EARLY_FAILURE_RETRY_WINDOW
        self.queue_segment_retry_delay = QUEUE_SEGMENT_RETRY_DELAY
        self.queue_segment_arrival_tolerance = max(0.02, QUEUE_SEGMENT_ARRIVAL_TOLERANCE)
        self.queue_segment_finalize_enabled = QUEUE_SEGMENT_FINALIZE_ENABLED
        self.queue_segment_final_yaw_tolerance = max(0.02, QUEUE_SEGMENT_FINAL_YAW_TOLERANCE)
        self.queue_segment_final_timeout = max(5.0, QUEUE_SEGMENT_FINAL_TIMEOUT)
        self.queue_segment_final_stable_hold = max(0.0, QUEUE_SEGMENT_FINAL_STABLE_HOLD)
        self.queue_segment_xy_fail_tolerance = max(
            self.queue_segment_arrival_tolerance, QUEUE_SEGMENT_XY_FAIL_TOLERANCE)
        self.queue_final_align_min_speed = max(0.0, QUEUE_FINAL_ALIGN_MIN_SPEED)
        self.queue_final_align_max_speed = max(
            self.queue_final_align_min_speed, QUEUE_FINAL_ALIGN_MAX_SPEED)
        self.queue_final_direct_yaw_gain = max(0.01, QUEUE_FINAL_DIRECT_YAW_GAIN)
        self.queue_final_align_expected_speed = max(0.01, QUEUE_FINAL_ALIGN_EXPECTED_SPEED)
        self.queue_final_align_timeout_margin = max(0.0, QUEUE_FINAL_ALIGN_TIMEOUT_MARGIN)
        self.queue_final_align_max_timeout = max(4.0, QUEUE_FINAL_ALIGN_MAX_TIMEOUT)
        self.queue_segment_nav_arrival_verify = QUEUE_SEGMENT_NAV_ARRIVAL_VERIFY
        self.queue_segment_anchor_enabled = QUEUE_SEGMENT_ANCHOR_ENABLED
        # Re-seeding Cartographer after every goal terminates the verified
        # trajectory before the replacement has passed its first-scan gate.
        # Keep continuous localization active instead; a failed optional
        # anchor must never make the next navigation request unavailable.
        self.post_goal_self_localization_enabled = False
        if POST_GOAL_SELF_LOCALIZATION_ENABLED:
            logger.warning(
                "ROBOT_POST_GOAL_SELF_LOCALIZATION_ENABLED is ignored: "
                "post-goal Cartographer trajectory re-seeding is disabled")
        self.post_goal_self_localization_timeout = max(0.5, POST_GOAL_SELF_LOCALIZATION_TIMEOUT)
        self.post_goal_self_localization_stable_sec = max(0.0, POST_GOAL_SELF_LOCALIZATION_STABLE_SEC)
        self.post_goal_self_localization_min_score = max(
            0.0, POST_GOAL_SELF_LOCALIZATION_MIN_SCORE)
        self.post_goal_self_localization_nontrivial_min_score = max(
            self.post_goal_self_localization_min_score,
            POST_GOAL_SELF_LOCALIZATION_NONTRIVIAL_MIN_SCORE)
        self.post_goal_self_localization_max_correction_distance = max(
            0.0, POST_GOAL_SELF_LOCALIZATION_MAX_CORRECTION_DISTANCE)
        self.post_goal_self_localization_max_correction_yaw = max(
            0.0, POST_GOAL_SELF_LOCALIZATION_MAX_CORRECTION_YAW)
        self.manual_relocalization_min_candidate_score = max(
            0.0, MANUAL_RELOCALIZATION_MIN_CANDIDATE_SCORE)
        self.manual_relocalization_strict_score = max(
            self.manual_relocalization_min_candidate_score,
            MANUAL_RELOCALIZATION_STRICT_SCORE)
        self.soft_drift_grace_sec = max(0.0, SOFT_DRIFT_GRACE_SEC)
        self.soft_drift_healthy_samples = max(1, SOFT_DRIFT_HEALTHY_SAMPLES)
        self.manual_relocalization_max_correction_distance = min(
            1.50, max(0.0, MANUAL_RELOCALIZATION_MAX_CORRECTION_DISTANCE))
        self.manual_relocalization_max_correction_yaw = min(
            0.80,
            max(0.0, MANUAL_RELOCALIZATION_MAX_CORRECTION_YAW))
        self.post_goal_self_localization_min_score_improvement = max(
            0.0, POST_GOAL_SELF_LOCALIZATION_MIN_SCORE_IMPROVEMENT)
        self.seeded_relocalization_min_origin_score = (
            SEEDED_RELOCALIZATION_MIN_ORIGIN_SCORE)
        self.post_goal_self_localization_negligible_distance = max(
            0.0, POST_GOAL_SELF_LOCALIZATION_NEGLIGIBLE_DISTANCE)
        self.post_goal_self_localization_negligible_yaw = max(
            0.0, POST_GOAL_SELF_LOCALIZATION_NEGLIGIBLE_YAW)
        self.queue_start_max_goal_distance = max(0.20, QUEUE_START_MAX_GOAL_DISTANCE)
        self.queue_start_goal_distance_warn_only = QUEUE_START_GOAL_DISTANCE_WARN_ONLY
        self.queue_stuck_recovery_enabled = QUEUE_STUCK_RECOVERY_ENABLED
        self.queue_stuck_timeout = max(1.0, QUEUE_STUCK_TIMEOUT)
        self.queue_stuck_min_move = max(0.0, QUEUE_STUCK_MIN_MOVE)
        self.queue_stuck_min_yaw = max(0.0, QUEUE_STUCK_MIN_YAW)
        self.queue_stuck_goal_distance_skip = max(0.0, QUEUE_STUCK_GOAL_DISTANCE_SKIP)
        self.queue_stuck_max_recoveries = max(0, QUEUE_STUCK_MAX_RECOVERIES)
        self.queue_stuck_spin_dist = max(0.0, QUEUE_STUCK_SPIN_DIST)
        self.queue_stuck_spin_timeout = max(1.0, QUEUE_STUCK_SPIN_TIMEOUT)
        self.queue_stuck_backup_enabled = QUEUE_STUCK_BACKUP_ENABLED
        self.queue_stuck_backup_distance = max(
            0.05, min(0.30, QUEUE_STUCK_BACKUP_DISTANCE))
        self.queue_stuck_backup_speed = max(
            0.01, min(0.05, QUEUE_STUCK_BACKUP_SPEED))
        self.queue_stuck_backup_timeout = max(
            1.0, min(30.0, QUEUE_STUCK_BACKUP_TIMEOUT))
        self.queue_stuck_direct_backup_enabled = QUEUE_STUCK_DIRECT_BACKUP_ENABLED
        self.queue_stuck_backup_rear_x = min(-0.05, QUEUE_STUCK_BACKUP_REAR_X)
        self.queue_stuck_backup_footprint_padding = max(
            0.0, min(0.15, QUEUE_STUCK_BACKUP_FOOTPRINT_PADDING))
        self.queue_stuck_backup_safety_margin = max(
            0.0, min(0.10, QUEUE_STUCK_BACKUP_SAFETY_MARGIN))
        self.queue_stuck_backup_sensor_max_age = max(
            0.10, min(1.0, QUEUE_STUCK_BACKUP_SENSOR_MAX_AGE))
        self.queue_stuck_backup_precheck_samples = max(
            1, min(5, QUEUE_STUCK_BACKUP_PRECHECK_SAMPLES))
        self.queue_stuck_side_clearance_deadband = max(0.0, QUEUE_STUCK_SIDE_CLEARANCE_DEADBAND)
        self.queue_stuck_scan_max_age = max(0.05, QUEUE_STUCK_SCAN_MAX_AGE)
        self.queue_stuck_laser_offset_x = QUEUE_STUCK_LASER_OFFSET_X
        self.queue_stuck_laser_offset_y = QUEUE_STUCK_LASER_OFFSET_Y
        self.queue_stuck_laser_cos_yaw = math.cos(QUEUE_STUCK_LASER_YAW)
        self.queue_stuck_laser_sin_yaw = math.sin(QUEUE_STUCK_LASER_YAW)
        self.queue_stuck_laser_flip_y = QUEUE_STUCK_LASER_FLIP_Y
        self.queue_obstacle_state_machine_enabled = QUEUE_OBSTACLE_STATE_MACHINE_ENABLED
        self.queue_obstacle_replan_distance = max(0.8, QUEUE_OBSTACLE_REPLAN_DISTANCE)
        self.queue_obstacle_emergency_distance = max(0.25, min(
            self.queue_obstacle_replan_distance, QUEUE_OBSTACLE_EMERGENCY_DISTANCE))
        self.queue_obstacle_front_half_width = max(0.10, QUEUE_OBSTACLE_FRONT_HALF_WIDTH)
        self.queue_obstacle_far_persist_sec = max(0.2, QUEUE_OBSTACLE_FAR_PERSIST_SEC)
        self.queue_obstacle_replan_cooldown_sec = max(1.0, QUEUE_OBSTACLE_REPLAN_COOLDOWN_SEC)
        self.queue_obstacle_dynamic_wait_sec = max(0.5, QUEUE_OBSTACLE_DYNAMIC_WAIT_SEC)
        self.queue_obstacle_clear_samples = max(1, QUEUE_OBSTACLE_CLEAR_SAMPLES)
        self.queue_obstacle_probe_yaw = max(0.5, min(math.pi, QUEUE_OBSTACLE_PROBE_YAW))
        self.queue_obstacle_probe_settle_sec = max(0.2, QUEUE_OBSTACLE_PROBE_SETTLE_SEC)
        self.queue_obstacle_blocked_replan_period_sec = max(0.5, QUEUE_OBSTACLE_BLOCKED_REPLAN_PERIOD_SEC)
        self.queue_continue_on_segment_failure = QUEUE_CONTINUE_ON_SEGMENT_FAILURE
        self.queue_max_consecutive_failures = max(1, QUEUE_MAX_CONSECUTIVE_FAILURES)
        self.queue_doorway_diag_enabled = QUEUE_DOORWAY_DIAG_ENABLED
        self.queue_diag_half_width = max(0.0, QUEUE_DIAG_HALF_WIDTH)
        self.queue_nav2_failure_recovery_enabled = QUEUE_NAV2_FAILURE_RECOVERY_ENABLED
        self.queue_nav2_failure_max_recoveries = max(0, QUEUE_NAV2_FAILURE_MAX_RECOVERIES)
        self.queue_nav2_failure_min_elapsed = max(0.0, QUEUE_NAV2_FAILURE_MIN_ELAPSED)
        self.queue_doorway_centering_enabled = QUEUE_DOORWAY_CENTERING_ENABLED
        self.queue_doorway_centering_max_attempts = max(0, QUEUE_DOORWAY_CENTERING_MAX_ATTEMPTS)
        self.queue_doorway_centering_duration = max(0.5, QUEUE_DOORWAY_CENTERING_DURATION)
        self.queue_doorway_centering_speed = max(0.02, QUEUE_DOORWAY_CENTERING_SPEED)
        self.queue_doorway_centering_min_front = max(0.10, QUEUE_DOORWAY_CENTERING_MIN_FRONT)
        self.queue_doorway_centering_min_side = max(0.05, QUEUE_DOORWAY_CENTERING_MIN_SIDE)
        self.queue_doorway_centering_side_gain = max(0.0, QUEUE_DOORWAY_CENTERING_SIDE_GAIN)
        self.queue_doorway_centering_yaw_gain = max(0.0, QUEUE_DOORWAY_CENTERING_YAW_GAIN)
        self.queue_doorway_centering_max_wz = max(0.02, QUEUE_DOORWAY_CENTERING_MAX_WZ)
        self.queue_doorway_centering_min_move = max(0.0, QUEUE_DOORWAY_CENTERING_MIN_MOVE)
        self._last_queue_summary = None
        self._last_queue_summary_lock = threading.Lock()
        self.single_structured_nav_enabled = SINGLE_STRUCTURED_NAV_ENABLED
        self.single_narrow_clearance_threshold = SINGLE_NARROW_CLEARANCE_THRESHOLD
        self.single_narrow_min_segment_length = SINGLE_NARROW_MIN_SEGMENT_LENGTH
        self.single_narrow_segment_merge_gap = SINGLE_NARROW_SEGMENT_MERGE_GAP
        self.single_narrow_entry_offset = SINGLE_NARROW_ENTRY_OFFSET
        self.single_narrow_exit_offset = SINGLE_NARROW_EXIT_OFFSET
        self.single_narrow_sample_step = SINGLE_NARROW_SAMPLE_STEP
        self.single_narrow_min_subgoal_spacing = SINGLE_NARROW_MIN_SUBGOAL_SPACING
        self.single_final_yaw_tolerance = SINGLE_FINAL_YAW_TOLERANCE
        self.single_final_refine_distance = SINGLE_FINAL_REFINE_DISTANCE
        self.single_final_accept_distance = max(
            self.single_final_refine_distance, SINGLE_FINAL_ACCEPT_DISTANCE)
        self.single_final_yaw_align_distance = max(
            self.single_final_accept_distance, SINGLE_FINAL_YAW_ALIGN_DISTANCE)
        self.single_final_refine_timeout = SINGLE_FINAL_REFINE_TIMEOUT
        self.single_approach_bearing_enabled = SINGLE_APPROACH_BEARING_ENABLED
        self.single_final_use_nav2_spin = SINGLE_FINAL_USE_NAV2_SPIN
        self.single_final_align_min_speed = SINGLE_FINAL_ALIGN_MIN_SPEED
        self.single_final_align_max_speed = SINGLE_FINAL_ALIGN_MAX_SPEED
        self.single_final_direct_yaw_gain = SINGLE_FINAL_DIRECT_YAW_GAIN
        self.single_final_nav_wait_timeout = SINGLE_FINAL_NAV_WAIT_TIMEOUT
        self.post_goal_refine_enabled = POST_GOAL_REFINE_ENABLED
        self.pose_health_max_tf_age_sec = POSE_HEALTH_MAX_TF_AGE_SEC
        self.pose_health_map_margin_m = POSE_HEALTH_MAP_MARGIN_M
        self.pose_health_max_jump_m = POSE_HEALTH_MAX_JUMP_M
        self.pose_health_max_speed_mps = POSE_HEALTH_MAX_SPEED_MPS
        self.pose_health_max_consecutive_jumps = max(1, POSE_HEALTH_MAX_CONSECUTIVE_JUMPS)
        self.final_alignment_health_stable_samples = FINAL_ALIGNMENT_HEALTH_STABLE_SAMPLES
        self.final_alignment_health_timeout_sec = FINAL_ALIGNMENT_HEALTH_TIMEOUT_SEC
        self.queue_odom_map_fusion_enabled = False
        if QUEUE_ODOM_MAP_FUSION_ENABLED:
            logger.warning(
                "ROBOT_QUEUE_ODOM_MAP_FUSION_ENABLED is ignored: direct "
                "Cartographer trajectory re-seeding is disabled")
        self.queue_odom_map_divergence_threshold_m = max(
            0.2, QUEUE_ODOM_MAP_DIVERGENCE_THRESHOLD_M)
        self.queue_odom_map_fusion_min_travel_m = max(
            0.5, QUEUE_ODOM_MAP_FUSION_MIN_TRAVEL_M)
        self.queue_odom_map_fusion_cooldown_sec = max(
            0.5, QUEUE_ODOM_MAP_FUSION_COOLDOWN_SEC)
        self._wheel_odom_lock = threading.Lock()
        self._latest_wheel_odom = None
        self._last_odom_map_fusion_time = 0.0
        self.home_dock_position_tolerance = HOME_DOCK_POSITION_TOLERANCE
        self.home_dock_yaw_tolerance = HOME_DOCK_YAW_TOLERANCE
        self.home_dock_lateral_tolerance = HOME_DOCK_LATERAL_TOLERANCE
        self.home_dock_longitudinal_tolerance = HOME_DOCK_LONGITUDINAL_TOLERANCE
        self.home_dock_refine_attempts = max(0, HOME_DOCK_REFINE_ATTEMPTS)
        self.home_dock_refine_timeout = HOME_DOCK_REFINE_TIMEOUT
        self.home_dock_direct_align_timeout = HOME_DOCK_DIRECT_ALIGN_TIMEOUT
        self.home_dock_direct_align_min_speed = HOME_DOCK_DIRECT_ALIGN_MIN_SPEED
        self.home_dock_direct_align_max_speed = HOME_DOCK_DIRECT_ALIGN_MAX_SPEED
        self.home_dock_direct_control_radius = max(0.05, HOME_DOCK_DIRECT_CONTROL_RADIUS)
        self.home_dock_back_in_standoff = max(0.05, HOME_DOCK_BACK_IN_STANDOFF)
        self.home_dock_back_in_standoff_tolerance = max(0.01, HOME_DOCK_BACK_IN_STANDOFF_TOLERANCE)
        self.home_dock_back_in_y_tolerance = max(0.005, HOME_DOCK_BACK_IN_Y_TOLERANCE)
        self.home_dock_back_in_y_retrim_tolerance = max(
            self.home_dock_back_in_y_tolerance,
            HOME_DOCK_BACK_IN_Y_RETRIM_TOLERANCE)
        self.home_dock_back_in_y_direct_step = max(0.005, HOME_DOCK_BACK_IN_Y_DIRECT_STEP)
        self.home_dock_back_in_y_direct_max = max(0.02, HOME_DOCK_BACK_IN_Y_DIRECT_MAX)
        self.home_dock_back_in_line_align_attempts = max(1, HOME_DOCK_BACK_IN_LINE_ALIGN_ATTEMPTS)
        self.home_dock_approach_enabled = HOME_DOCK_APPROACH_ENABLED
        self.home_dock_approach_distance = HOME_DOCK_APPROACH_DISTANCE
        self.home_dock_forward_distance = max(0.10, HOME_DOCK_FORWARD_DISTANCE)
        self.home_dock_forward_speed = max(0.02, HOME_DOCK_FORWARD_SPEED)
        self.home_dock_forward_timeout = max(5.0, HOME_DOCK_FORWARD_TIMEOUT)
        self.home_dock_approach_timeout = HOME_DOCK_APPROACH_TIMEOUT
        self.home_dock_final_timeout = HOME_DOCK_FINAL_TIMEOUT
        self.home_dock_back_in_yaw_tolerance = HOME_DOCK_BACK_IN_YAW_TOLERANCE
        self.home_dock_back_in_align_timeout = HOME_DOCK_BACK_IN_ALIGN_TIMEOUT
        self.home_dock_back_in_align_min_speed = HOME_DOCK_BACK_IN_ALIGN_MIN_SPEED
        self.home_dock_back_in_align_max_speed = HOME_DOCK_BACK_IN_ALIGN_MAX_SPEED
        self.home_dock_back_in_direct_timeout = max(
            3.0, HOME_DOCK_BACK_IN_DIRECT_TIMEOUT)
        self.home_dock_laser_fallback_enabled = HOME_DOCK_LASER_FALLBACK_ENABLED
        self.home_dock_laser_reverse_speed = min(
            0.04, max(0.01, HOME_DOCK_LASER_REVERSE_SPEED))
        self.home_dock_laser_max_reverse_distance = min(
            1.20, max(0.10, HOME_DOCK_LASER_MAX_REVERSE_DISTANCE))
        self.home_dock_laser_rear_contact_offset = max(
            0.05, HOME_DOCK_LASER_REAR_CONTACT_OFFSET)
        self.home_dock_laser_tag_xy_tolerance = min(
            0.05, max(0.005, HOME_DOCK_LASER_TAG_XY_TOLERANCE))
        self.home_dock_laser_tag_yaw_tolerance = min(
            0.10, max(0.01, HOME_DOCK_LASER_TAG_YAW_TOLERANCE))
        self.home_dock_laser_tag_step = min(
            0.30, max(0.05, HOME_DOCK_LASER_TAG_STEP))
        self.home_dock_laser_tag_timeout = max(
            20.0, HOME_DOCK_LASER_TAG_TIMEOUT)
        self.home_dock_laser_contact_creep_distance = min(
            0.10, max(0.0, HOME_DOCK_LASER_CONTACT_CREEP_DISTANCE))
        self.home_dock_laser_contact_creep_speed = min(
            self.home_dock_laser_reverse_speed,
            max(0.005, HOME_DOCK_LASER_CONTACT_CREEP_SPEED))
        self.home_dock_laser_yaw_hold_gain = max(
            0.0, HOME_DOCK_LASER_YAW_HOLD_GAIN)
        self.home_dock_laser_lateral_hold_gain = max(
            0.0, HOME_DOCK_LASER_LATERAL_HOLD_GAIN)
        self.home_dock_laser_angular_max = min(
            0.10, max(0.01, HOME_DOCK_LASER_ANGULAR_MAX))
        self.home_dock_laser_lateral_abort = max(
            self.home_dock_back_in_y_tolerance,
            HOME_DOCK_LASER_LATERAL_ABORT)
        self.home_dock_laser_stall_window_sec = max(
            0.5, HOME_DOCK_LASER_STALL_WINDOW_SEC)
        self.home_dock_laser_stall_min_progress = max(
            0.002, HOME_DOCK_LASER_STALL_MIN_PROGRESS)
        self.home_dock_laser_amcl_max_age_sec = max(
            0.2, HOME_DOCK_LASER_AMCL_MAX_AGE_SEC)
        self.home_dock_laser_charge_confirm_sec = max(
            0.2, HOME_DOCK_LASER_CHARGE_CONFIRM_SEC)
        self.go_home_behavior_tree = GO_HOME_BEHAVIOR_TREE
        self.precise_behavior_tree = os.path.join(
            get_package_share_directory('slam_control'), 'behavior_trees', 'nav_precision.xml')
        logger.info("Go-home behavior tree: %s", self.go_home_behavior_tree or "<Nav2 default>")
        self._last_pose_health_sample = None
        self._pose_health_jump_count = 0
        self.task_manager = NavigationTaskManager(self, RobotState, TaskResult)
        self._nav_task_active = self.task_manager.active
        self._navigation_status_lock = threading.Lock()
        self._navigation_phase = "idle"
        self._last_navigation_result = None
        self._last_navigation_finished_at = None
        self._last_reported_pose = None
        self._last_reported_pose_lock = threading.Lock()
        self._trusted_pose_file_lock = threading.Lock()
        self._trusted_pose_persistence_started = False
        self._pose_restore_done = threading.Event()
        self._leaving_charger_display_until = 0.0
        # Navigation health uses this; /current_pose always reports TF pose when available.
        self._pose_trusted = threading.Event()
        self._localization_bootstrap_started = False
        self._localization_generation = 0
        self._localization_generation_lock = threading.RLock()
        self._startup_relocalization_generation = None
        self._startup_relocalization_started_monotonic = None
        self._startup_relocalization_request_id = None
        self._startup_relocalization_expected_pose = None
        self._startup_relocalization_seed_pose = None
        self._startup_relocalization_probe_attempts = 0
        self._startup_relocalization_retry_after_monotonic = 0.0
        self._startup_relocalization_probe_exhausted_logged = False
        self._startup_relocalization_rejection_logged_id = None
        self._startup_dock_evidence = []
        self._startup_dock_evidence_lock = threading.Lock()
        self._startup_dock_candidate_promotions = 0
        self._startup_implicit_relocalization_status = None
        self._startup_implicit_relocalization_generation = None
        self._localization_drift_lock = threading.Lock()
        self._latest_localization_drift = None
        self._latest_localization_drift_time = 0.0
        self._automatic_global_relocalization_generation = None
        self._localization_mode_lock = threading.Lock()
        self._localization_mode = (
            "navigation_local_initializing"
            if STARTUP_LOCALIZATION_CONFIG == NAVIGATION_LOCALIZATION_CONFIG
            else "startup_global"
        )
        self._localization_config = STARTUP_LOCALIZATION_CONFIG
        self._localization_switching = threading.Event()
        self._navigation_localization_ready = threading.Event()
        # Do not block navigation at boot with historical manual relocalization lock.
        # The robot uses automatic localization after power-on and should be navigable
        # without requiring /set_initial_pose.
        self._manual_relocalization_required = False
        if os.path.exists(RELOCALIZATION_LOCK_FILE):
            logger.warning(
                "Ignoring stale manual relocalization lock at startup: %s",
                RELOCALIZATION_LOCK_FILE
            )
            self._set_manual_relocalization_required(False, "startup auto-clear relocalization lock")
        self._setup_log_subscription()

        self._setup_routes()

        # Fixed-dock startup starts in set_nav_handle(), after the active map is known.

    def _start_ros_executor(self):
        """全部 ROS 对象构造完成后，仅启动一次 executor。"""
        with self._executor_state_lock:
            if self._executor_started:
                return False
            if self._executor_failed.is_set():
                raise RuntimeError(self._executor_failure_reason)
            self._executor_started = True
            self.spin_thread.start()
            return True

    def _executor_health(self):
        if self._executor_failed.is_set():
            return False, self._executor_failure_reason or 'ROS executor failed'
        if not self._executor_started or not self.spin_thread.is_alive():
            return False, 'ROS executor is not running'
        return True, ''

    def _start_localization_bootstrap(self):
        if self._localization_bootstrap_started:
            return
        self._localization_bootstrap_started = True

        generation = self._current_localization_generation()
        threading.Thread(
            target=self._restore_initial_pose_when_ready,
            args=(generation,),
            name="FixedDockPoseRestorer",
            daemon=True).start()

        threading.Thread(
            target=self._startup_localization_recovery_loop,
            name="StartupLocalizationRecovery",
            daemon=True).start()

    def _startup_localization_recovery_loop(self):
        """Recover startup localization without depending on an HTTP client poll."""
        while not self._navigation_localization_ready.wait(0.5):
            try:
                self._try_recover_startup_localization_ready(
                    "background startup recovery")
            except Exception as error:
                logger.warning("Startup localization recovery monitor failed: %s", error)

    def _current_localization_generation(self):
        with self._localization_generation_lock:
            return self._localization_generation

    def _bump_localization_generation(self):
        with self._localization_generation_lock:
            self._localization_generation += 1
            return self._localization_generation

    def _begin_localization_transition(self, mode, config):
        with self._localization_generation_lock:
            self._localization_generation += 1
            generation = self._localization_generation
            self._navigation_localization_ready.clear()
            self._pose_trusted.clear()
            self._pose_restore_done.clear()
            self._localization_switching.clear()
            self._set_localization_mode(mode, config)
            self._localization_source = (
                'manual_initial_pose'
                if mode == 'manual_initial_pose_pending'
                else (
                    'fixed_dock_startup'
                    if mode in (
                        'navigation_local_initializing',
                        'startup_global')
                    else str(mode)
                )
            )
            self._startup_relocalization_generation = None
            self._startup_relocalization_started_monotonic = None
            self._startup_relocalization_request_id = None
            self._startup_relocalization_expected_pose = None
            self._startup_relocalization_seed_pose = None
            self._startup_relocalization_probe_attempts = 0
            self._startup_relocalization_retry_after_monotonic = 0.0
            self._startup_relocalization_probe_exhausted_logged = False
            self._startup_relocalization_rejection_logged_id = None
            self._startup_implicit_relocalization_status = None
            self._startup_implicit_relocalization_generation = None
            self._last_localization_failure_reason = None
            self._relocalization_request_context = {}
            with self._relocalization_condition:
                self._last_relocalization_started = None
                self._last_relocalization_status = None
                self._last_relocalization_diagnostic = None
                self._latest_relocalization_trajectory_id = -1
        return generation

    def _mark_pose_untrusted(self, reason, generation=None):
        with self._localization_generation_lock:
            if (
                    generation is not None
                    and generation != self._localization_generation
            ):
                return False
            self._pose_trusted.clear()
            self._last_localization_failure_reason = str(reason)
        logger.warning("Pose marked untrusted: %s", reason)
        return True

    def _mark_pose_trusted(self, reason):
        with self._localization_generation_lock:
            self._pose_trusted.set()
            self._pose_restore_done.set()
            self._last_localization_failure_reason = None
        logger.info("Pose trusted for navigation: %s", reason)

    def _prepare_startup_relocalization_retry(self, generation, reason):
        """Keep a failed seed recoverable by later map-editor/nav polling."""
        with self._localization_generation_lock:
            if generation != self._localization_generation:
                return False
            self._navigation_localization_ready.clear()
            self._pose_trusted.clear()
            self._set_localization_mode(
                "navigation_local_initializing",
                NAVIGATION_LOCALIZATION_CONFIG)
            self._startup_relocalization_generation = generation
            self._startup_relocalization_started_monotonic = None
            self._startup_relocalization_request_id = None
            self._startup_relocalization_expected_pose = None
            self._startup_relocalization_probe_attempts = 0
            self._startup_relocalization_retry_after_monotonic = 0.0
            self._startup_relocalization_probe_exhausted_logged = False
            self._startup_relocalization_rejection_logged_id = None
            self._pose_restore_done.set()
        logger.info("Localization remains recoverable after %s", reason)
        return True

    def _set_localization_mode(self, mode, config, generation=None):
        if generation is None:
            with self._localization_mode_lock:
                self._localization_mode = mode
                self._localization_config = config
            return True
        with self._localization_generation_lock:
            if generation != self._localization_generation:
                return False
            with self._localization_mode_lock:
                self._localization_mode = mode
                self._localization_config = config
            return True

    def _commit_navigation_localization_ready(
            self, generation, reason, allow_manual_required=False):
        """Publish navigation readiness only for the current localization run."""
        with self._localization_generation_lock:
            if generation != self._localization_generation:
                return False
            if self._manual_relocalization_required and not allow_manual_required:
                return False
            self._set_localization_mode(
                "navigation_local", NAVIGATION_LOCALIZATION_CONFIG)
            self._mark_pose_trusted(reason)
            self._navigation_localization_ready.set()
            return True

    def _get_localization_status(self):
        with self._localization_mode_lock:
            return {
                'mode': self._localization_mode,
                'config': self._localization_config,
                'switching': self._localization_switching.is_set(),
                'navigation_ready': self._navigation_localization_ready.is_set(),
                'pose_trusted': self._pose_trusted.is_set(),
            }

    def _wait_initialpose_subscriber(
            self, timeout_sec, localization_generation=None):
        if localization_generation is None:
            localization_generation = (
                self._current_localization_generation())
        deadline = time.time() + max(1.0, float(timeout_sec))
        while time.time() < deadline:
            if (
                    localization_generation !=
                    self._current_localization_generation()
            ):
                return False
            try:
                if self.navigator.count_subscribers('initialpose') > 0:
                    return True
            except Exception:
                pass
            time.sleep(0.25)
        return False

    def _wait_relocalization_status_publisher(self, timeout_sec):
        deadline = time.monotonic() + max(0.1, float(timeout_sec))
        while time.monotonic() < deadline:
            try:
                if self.navigator.count_publishers(
                        '/cartographer/relocalization_status') > 0:
                    return True
            except Exception:
                pass
            time.sleep(0.1)
        return False

    def _wait_static_map_received(
            self, timeout_sec, localization_generation=None):
        with self._static_map_lock:
            map_generation = self._static_map_expected_generation
        if localization_generation is None:
            localization_generation = self._current_localization_generation()
        deadline = time.monotonic() + max(0.1, float(timeout_sec))
        while time.monotonic() < deadline:
            if (
                    localization_generation is not None
                    and localization_generation !=
                    self._current_localization_generation()
            ):
                return False
            with self._static_map_lock:
                if self._static_map_expected_generation != map_generation:
                    return False
                if (
                        self._static_map_received
                        and self._static_map_received_generation ==
                        map_generation
                ):
                    return True
            time.sleep(0.1)
        return False

    def _switch_to_navigation_localization_if_needed(self, reason, generation=None, seed_pose=None):
        with self._relocalization_transaction_lock:
            return self._switch_to_navigation_localization_if_needed_locked(
                reason, generation, seed_pose)

    def _switch_to_navigation_localization_if_needed_locked(
            self, reason, generation=None, seed_pose=None):
        commit_generation = (
            self._current_localization_generation()
            if generation is None else generation
        )
        if commit_generation != self._current_localization_generation():
            logger.info("Skipping stale localization config switch")
            return False
        status = self._get_localization_status()
        if (
            status.get('config') == NAVIGATION_LOCALIZATION_CONFIG and
            not status.get('switching')
        ):
            if not self._commit_navigation_localization_ready(
                    commit_generation, reason):
                logger.info("Skipping stale localization config completion")
                return False
            logger.info(
                "Navigation localization config is already active after %s; keeping current Cartographer instance",
                reason)
            return True

        if (not AUTO_SWITCH_TO_NAVIGATION_LOCALIZATION
                or STARTUP_LOCALIZATION_CONFIG == NAVIGATION_LOCALIZATION_CONFIG):
            return self._commit_navigation_localization_ready(
                commit_generation, reason)

        if not self.navigation_manager:
            logger.warning("Navigation manager unavailable; cannot switch localization config")
            self._prepare_startup_relocalization_retry(
                commit_generation,
                "navigation localization switch skipped: no manager")
            self._mark_pose_untrusted(
                "navigation localization switch skipped: no manager",
                commit_generation)
            return False

        try:
            if seed_pose is not None:
                x, y, theta = seed_pose
            else:
                x, y, theta = self.navigator.getCurrentPose()
            x = float(x)
            y = float(y)
            theta = self._normalize_angle(float(theta))
            if not all(math.isfinite(v) for v in (x, y, theta)):
                logger.warning("Cannot switch localization config because current pose is invalid")
                self._prepare_startup_relocalization_retry(
                    commit_generation,
                    "navigation localization switch invalid seed")
                self._mark_pose_untrusted(
                    "navigation localization switch skipped: invalid pose",
                    commit_generation)
                return False

            with self._localization_generation_lock:
                if commit_generation != self._localization_generation:
                    return False
                self._navigation_localization_ready.clear()
                self._localization_switching.set()
                self._set_localization_mode(
                    "switching_to_navigation_local",
                    NAVIGATION_LOCALIZATION_CONFIG,
                    commit_generation)
            logger.info(
                "Switching Cartographer from %s to %s after %s, seed pose x=%.3f y=%.3f yaw=%.3f",
                STARTUP_LOCALIZATION_CONFIG, NAVIGATION_LOCALIZATION_CONFIG, reason, x, y, theta)

            if not self.navigation_manager.switch_localization_config(NAVIGATION_LOCALIZATION_CONFIG):
                if commit_generation != self._current_localization_generation():
                    logger.info(
                        "Skipping stale localization process switch failure")
                    return False
                self._prepare_startup_relocalization_retry(
                    commit_generation,
                    "navigation localization process switch failed")
                self._mark_pose_untrusted(
                    "navigation localization switch failed",
                    commit_generation)
                return False

            time.sleep(max(0.0, LOCALIZATION_SWITCH_SETTLE_SEC))
            if commit_generation != self._current_localization_generation():
                logger.info("Skipping stale localization seed after config switch")
                return False

            if not self._wait_initialpose_subscriber(
                    BOOT_INITIAL_POSE_SUB_TIMEOUT_SEC,
                    commit_generation):
                if commit_generation != self._current_localization_generation():
                    logger.info(
                        "Skipping stale localization subscriber wait")
                    return False
                logger.warning("Cartographer initialpose subscriber not available after config switch")
                self._prepare_startup_relocalization_retry(
                    commit_generation,
                    "navigation localization switch subscriber unavailable")
                self._mark_pose_untrusted(
                    "navigation localization switch did not expose initialpose",
                    commit_generation)
                return False

            if not self._wait_static_map_received(
                    BOOT_INITIAL_POSE_SUB_TIMEOUT_SEC,
                    commit_generation):
                if commit_generation != self._current_localization_generation():
                    logger.info(
                        "Skipping stale localization static map wait")
                    return False
                self._prepare_startup_relocalization_retry(
                    commit_generation,
                    "navigation localization switch static map unavailable")
                self._mark_pose_untrusted(
                    "navigation localization switch did not find the static map",
                    commit_generation)
                return False

            requested_pose = (x, y, theta)
            scan_status, _ = self._publish_initial_pose_and_wait_status(
                requested_pose,
                max(
                    self.post_goal_self_localization_timeout,
                    STARTUP_RELOCALIZATION_PROBE_TIMEOUT_SEC),
                commit_generation)
            if commit_generation != self._current_localization_generation():
                logger.info(
                    "Skipping stale localization scan validation result")
                return False
            corrected_pose_ok = (
                scan_status is not None
                and self._scan_relocalization_status_ok(scan_status)
            )
            seed_pose_ok = (
                scan_status is not None
                and self._scan_relocalization_seed_pose_ok(scan_status)
            )
            if not corrected_pose_ok and not seed_pose_ok:
                self._prepare_startup_relocalization_retry(
                    commit_generation,
                    "navigation localization switch scan validation failed")
                self._mark_pose_untrusted(
                    "navigation localization switch was not scan validated",
                    commit_generation)
                return False
            expected_pose = (
                self._matched_pose_from_status(scan_status)
                if corrected_pose_ok else requested_pose)
            self._last_pose_health_sample = None
            stable_pose = (
                self._wait_stable_relocalized_pose(
                    expected_pose,
                    "navigation localization switch",
                    LOCALIZATION_SWITCH_READY_TIMEOUT_SEC,
                    abort_on_cancel=False,
                    localization_generation=commit_generation)
                if expected_pose is not None else None)
            if stable_pose is None:
                if commit_generation != self._current_localization_generation():
                    logger.info(
                        "Skipping stale localization stability failure")
                    return False
                self._prepare_startup_relocalization_retry(
                    commit_generation,
                    "navigation localization switch stability check failed")
                self._mark_pose_untrusted(
                    "navigation localization switch did not produce a stable pose",
                    commit_generation)
                return False
            if commit_generation != self._current_localization_generation():
                logger.info("Skipping stale localization switch completion")
                return False

            if not self._commit_navigation_localization_ready(
                    commit_generation,
                    f"navigation localization active after {reason}"):
                logger.info("Skipping stale localization switch completion")
                return False
            logger.info("Navigation localization config is active: %s", NAVIGATION_LOCALIZATION_CONFIG)
            return True
        except Exception as e:
            logger.error("Failed to switch localization config: %s", e)
            if commit_generation != self._current_localization_generation():
                return False
            self._prepare_startup_relocalization_retry(
                commit_generation,
                "navigation localization switch exception")
            self._mark_pose_untrusted(
                f"navigation localization switch exception: {e}",
                commit_generation)
            return False
        finally:
            if commit_generation == self._current_localization_generation():
                self._localization_switching.clear()

    def _apply_manual_initial_pose(
            self, x, y, theta, generation, previous_pose=None):
        with self._relocalization_transaction_lock:
            return self._apply_manual_initial_pose_locked(
                x, y, theta, generation, previous_pose)

    def _apply_manual_initial_pose_locked(
            self, x, y, theta, generation, previous_pose=None):
        commit_generation = (
            self._current_localization_generation()
            if generation is None else generation
        )
        trajectory_id = None
        try:
            with self._localization_generation_lock:
                if commit_generation != self._localization_generation:
                    logger.info("Skipping stale manual initial pose request")
                    return
                self._pose_restore_done.set()
                self._last_pose_health_sample = None
            status = self._get_localization_status()
            has_initialpose_subscriber = self._wait_initialpose_subscriber(
                timeout_sec=1.0,
                localization_generation=commit_generation)
            if commit_generation != self._current_localization_generation():
                logger.info(
                    "Skipping stale manual initial pose subscriber probe")
                return
            needs_localization_start = (
                status.get('config') != NAVIGATION_LOCALIZATION_CONFIG
                or not has_initialpose_subscriber
            )

            if needs_localization_start:
                if not self.navigation_manager:
                    logger.warning("Manual initial pose cannot start localization: no navigation manager")
                    self._prepare_startup_relocalization_retry(
                        commit_generation, "manual initial pose: no manager")
                    self._mark_pose_untrusted(
                        "manual initial pose skipped: no navigation manager",
                        commit_generation)
                    return
                with self._localization_generation_lock:
                    if commit_generation != self._localization_generation:
                        return
                    with self._localization_generation_lock:
                        if generation != self._localization_generation:
                            return
                        self._navigation_localization_ready.clear()
                        self._localization_switching.set()
                    self._set_localization_mode(
                        "switching_to_navigation_local",
                        NAVIGATION_LOCALIZATION_CONFIG,
                        commit_generation)
                logger.info(
                    "Manual initial pose starts navigation localization: x=%.3f y=%.3f yaw=%.3f",
                    x, y, theta)
                if not self.navigation_manager.switch_localization_config(NAVIGATION_LOCALIZATION_CONFIG):
                    if commit_generation != self._current_localization_generation():
                        logger.info(
                            "Skipping stale manual localization start failure")
                        return
                    self._prepare_startup_relocalization_retry(
                        commit_generation,
                        "manual initial pose localization start failed")
                    self._mark_pose_untrusted(
                        "manual initial pose localization start failed",
                        commit_generation)
                    return
                time.sleep(max(0.0, LOCALIZATION_SWITCH_SETTLE_SEC))

            if commit_generation != self._current_localization_generation():
                logger.info("Skipping stale manual initial pose after localization start")
                return

            if not self._wait_initialpose_subscriber(
                    BOOT_INITIAL_POSE_SUB_TIMEOUT_SEC,
                    commit_generation):
                if commit_generation != self._current_localization_generation():
                    logger.info(
                        "Skipping stale manual localization subscriber wait")
                    return
                logger.warning("Manual initial pose failed: Cartographer initialpose subscriber not available")
                self._prepare_startup_relocalization_retry(
                    commit_generation,
                    "manual initial pose subscriber unavailable")
                self._mark_pose_untrusted(
                    "manual initial pose did not find initialpose subscriber",
                    commit_generation)
                return
            if not self._wait_static_map_received(
                    BOOT_INITIAL_POSE_SUB_TIMEOUT_SEC,
                    commit_generation):
                if commit_generation != self._current_localization_generation():
                    logger.info(
                        "Skipping stale manual localization static map wait")
                    return
                self._prepare_startup_relocalization_retry(
                    commit_generation,
                    "manual initial pose static map unavailable")
                self._mark_pose_untrusted(
                    "manual initial pose did not find the static map",
                    commit_generation)
                return

            requested_pose = (
                float(x), float(y), self._normalize_angle(float(theta)))
            manual_requested_pose = requested_pose
            candidate_recheck_ok = False
            scan_status, trajectory_id = self._publish_initial_pose_and_wait_status(
                requested_pose, self.post_goal_self_localization_timeout,
                commit_generation)
            if commit_generation != self._current_localization_generation():
                logger.info(
                    "Skipping stale manual scan validation result")
                return
            scan_status_ok = (
                scan_status is not None
                and self._scan_relocalization_status_ok(scan_status))
            corrected_pose = (
                self._matched_pose_from_status(scan_status)
                if scan_status_ok else None)
            corrected_pose_ok = (
                scan_status_ok
                and self._manual_relocalization_within_tolerance(scan_status)
                and self._manual_relocalization_pose_within_tolerance(
                    corrected_pose, manual_requested_pose)
            )
            if (
                    not corrected_pose_ok
                    and scan_status is not None
                    and self._manual_relocalization_candidate_ok(scan_status)):
                candidate_pose = self._matched_pose_from_status(scan_status)
                if candidate_pose is not None:
                    if commit_generation != self._current_localization_generation():
                        logger.info(
                            "Skipping stale manual coarse relocalization recheck")
                        return
                    logger.info(
                        "Manual initial pose coarse match accepted for strict "
                        "recheck: correction_distance=%.3f correction_yaw=%.3f",
                        float(scan_status['correction_distance']),
                        float(scan_status['correction_yaw']))
                    requested_pose = candidate_pose
                    scan_status, trajectory_id = self._publish_initial_pose_and_wait_status(
                        requested_pose,
                        self.post_goal_self_localization_timeout,
                        commit_generation)
                    if (
                            commit_generation !=
                            self._current_localization_generation()
                    ):
                        logger.info(
                            "Skipping stale manual coarse recheck result")
                        return
                    scan_status_ok = (
                        scan_status is not None
                        and self._scan_relocalization_status_ok(scan_status))
                    corrected_pose = (
                        self._matched_pose_from_status(scan_status)
                        if scan_status_ok else None)
                    corrected_pose_ok = (
                        scan_status_ok
                        and self._manual_relocalization_within_tolerance(
                            scan_status)
                        and self._manual_relocalization_pose_within_tolerance(
                            corrected_pose, manual_requested_pose)
                    )
                    candidate_recheck_ok = (
                        not corrected_pose_ok
                        and scan_status is not None
                        and self._manual_relocalization_recheck_ok(
                            scan_status, manual_requested_pose)
                    )
            if not corrected_pose_ok and not candidate_recheck_ok:
                if commit_generation != self._current_localization_generation():
                    return
                origin_score = (
                    scan_status.get('origin_score')
                    if scan_status else None)
                logger.warning(
                    "Manual initial pose rejected by scan validation: "
                    "origin_score=%s correction must be <=%.3fm and <=%.3frad",
                    origin_score,
                    self.manual_relocalization_max_correction_distance,
                    self.manual_relocalization_max_correction_yaw)
                if self._rollback_manual_initial_pose(
                        previous_pose, commit_generation, trajectory_id,
                        "manual initial pose rejected"):
                    return False
                self._prepare_startup_relocalization_retry(
                    commit_generation,
                    "manual initial pose scan validation failed")
                self._mark_pose_untrusted(
                    "manual initial pose did not match the current scan",
                    commit_generation)
                return False
            expected_pose = (
                corrected_pose
                if corrected_pose_ok else requested_pose)
            stable_pose = (
                self._wait_stable_relocalized_pose(
                    expected_pose,
                    "manual initial pose",
                    self.post_goal_self_localization_timeout,
                    abort_on_cancel=False,
                    localization_generation=commit_generation)
                if expected_pose is not None else None)
            if stable_pose is None:
                if commit_generation != self._current_localization_generation():
                    logger.info(
                        "Skipping stale manual pose stability failure")
                    return
                if self._rollback_manual_initial_pose(
                        previous_pose, commit_generation, trajectory_id,
                        "manual initial pose stability check failed"):
                    return False
                self._prepare_startup_relocalization_retry(
                    commit_generation,
                    "manual initial pose stability check failed")
                self._mark_pose_untrusted(
                    "manual initial pose did not produce a stable pose",
                    commit_generation)
                return False
            if commit_generation != self._current_localization_generation():
                logger.info("Skipping stale manual initial pose completion")
                return

            # The validated trajectory is ready to publish. Clear the
            # process-switch marker before commit; navigation remains
            # blocked by navigation_ready until the commit below succeeds.
            self._localization_switching.clear()
            if not self._commit_navigation_localization_ready(
                    commit_generation,
                    "manual initial pose received",
                    allow_manual_required=True):
                logger.info("Skipping stale manual initial pose completion")
                return
            with self._localization_generation_lock:
                if commit_generation != self._localization_generation:
                    return
                self._set_manual_relocalization_required(
                    False, "manual initial pose received")
            logger.info(
                "Manual initial pose applied: x=%.3f, y=%.3f, theta=%.3f",
                *stable_pose)
            return True
        except Exception as e:
            logger.error("Manual initial pose worker failed: %s", e)
            if commit_generation != self._current_localization_generation():
                return False
            if self._rollback_manual_initial_pose(
                    previous_pose, commit_generation, trajectory_id,
                    "manual initial pose exception"):
                return False
            self._prepare_startup_relocalization_retry(
                commit_generation, "manual initial pose exception")
            self._mark_pose_untrusted(
                f"manual initial pose exception: {e}",
                commit_generation)
            return False
        finally:
            if commit_generation == self._current_localization_generation():
                self._localization_switching.clear()

    def _rollback_manual_initial_pose(
            self, previous_pose, generation, trajectory_id, context):
        if previous_pose is None or trajectory_id is None:
            return False
        if not self._rollback_post_goal_relocalization(
                previous_pose, context, generation, trajectory_id):
            return False
        self._localization_switching.clear()
        return self._commit_navigation_localization_ready(
            generation,
            f"{context}: previous trusted pose restored",
            allow_manual_required=True)

    def _cache_reported_pose(self, x, y, theta):
        if not all(math.isfinite(v) for v in (x, y, theta)):
            return
        with self._last_reported_pose_lock:
            self._last_reported_pose = {
                'x': float(x),
                'y': float(y),
                'theta': self._normalize_angle(float(theta)),
                'stamp': time.time(),
            }

    def _get_cached_reported_pose(self):
        with self._last_reported_pose_lock:
            if not self._last_reported_pose:
                return None
            return dict(self._last_reported_pose)

    def _set_manual_relocalization_required(self, required, reason):
        self._manual_relocalization_required = bool(required)
        try:
            if required:
                os.makedirs(os.path.dirname(RELOCALIZATION_LOCK_FILE), exist_ok=True)
                with open(RELOCALIZATION_LOCK_FILE, 'w', encoding='utf-8') as f:
                    f.write(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {reason}\n")
                logger.warning("Manual relocalization required: %s", reason)
            elif os.path.exists(RELOCALIZATION_LOCK_FILE):
                os.remove(RELOCALIZATION_LOCK_FILE)
                logger.info("Manual relocalization lock cleared: %s", reason)
        except Exception as e:
            logger.warning("Failed to update manual relocalization lock: %s", e)

    def _restore_initial_pose_when_ready(self, generation=None):
        with self._relocalization_transaction_lock:
            return self._restore_initial_pose_when_ready_locked(generation)

    def _start_pose_restore_for_generation(self, generation):
        threading.Thread(
            target=self._restore_initial_pose_when_ready,
            args=(generation,),
            name="PoseRestorer",
            daemon=True).start()

    def _restore_initial_pose_when_ready_locked(self, generation=None):
        try:
            if generation is None:
                generation = self._current_localization_generation()
            with self._localization_generation_lock:
                if generation != self._localization_generation:
                    logger.info("Skipping stale startup pose restore request")
                    return
                self._startup_relocalization_generation = generation
                self._startup_relocalization_started_monotonic = None
                self._startup_relocalization_request_id = None
                self._startup_relocalization_expected_pose = None
                self._startup_relocalization_probe_attempts = 0
                self._startup_relocalization_retry_after_monotonic = 0.0
                self._startup_relocalization_probe_exhausted_logged = False
                self._startup_relocalization_rejection_logged_id = None
                self._startup_implicit_relocalization_status = None
                self._startup_implicit_relocalization_generation = None
            dock_evidence_lock = getattr(self, '_startup_dock_evidence_lock', None)
            if dock_evidence_lock is not None:
                with dock_evidence_lock:
                    self._startup_dock_evidence = []
            else:
                self._startup_dock_evidence = []
            self._startup_dock_candidate_promotions = 0
            pose = self._resolve_startup_pose()
            if pose:
                requested_pose = (
                    float(pose['x']), float(pose['y']),
                    self._normalize_angle(float(pose['theta'])))
                with self._localization_generation_lock:
                    if generation != self._localization_generation:
                        return
                    # Every retry in this generation must use this calibrated
                    # dock seed, even if TF or a previous match says otherwise.
                    self._startup_relocalization_seed_pose = requested_pose
                is_dock_startup_pose = str(pose.get('source', '')).startswith('dock_pose_from_')
                status = self._get_localization_status()
                if (
                    is_dock_startup_pose
                    and status.get('config') != NAVIGATION_LOCALIZATION_CONFIG
                ):
                    if generation is not None and generation != self._current_localization_generation():
                        logger.info("Skipping stale dock startup localization request")
                        return
                    if not self.navigation_manager:
                        logger.warning("Dock startup localization cannot start navigation config: no manager")
                        self._prepare_startup_relocalization_retry(
                            generation, "dock startup has no navigation manager")
                        self._mark_pose_untrusted(
                            "dock startup localization skipped: no navigation manager",
                            generation)
                        return

                    self._navigation_localization_ready.clear()
                    self._localization_switching.set()
                    logger.info(
                        "Dock startup pose resolved; starting %s before publishing fixed initial pose "
                        "x=%.3f y=%.3f yaw=%.3f",
                        NAVIGATION_LOCALIZATION_CONFIG, pose['x'], pose['y'], pose['theta'])
                    try:
                        if not self.navigation_manager.switch_localization_config(NAVIGATION_LOCALIZATION_CONFIG):
                            if generation != self._current_localization_generation():
                                logger.info(
                                    "Skipping stale dock localization "
                                    "process switch failure")
                                return
                            self._prepare_startup_relocalization_retry(
                                generation,
                                "dock startup navigation localization start failed")
                            self._mark_pose_untrusted(
                                "dock startup navigation localization start failed",
                                generation)
                            return
                        self._set_localization_mode(
                            "dock_startup_navigation_local",
                            NAVIGATION_LOCALIZATION_CONFIG,
                            generation)
                        time.sleep(max(0.0, LOCALIZATION_SWITCH_SETTLE_SEC))
                    finally:
                        if generation == self._current_localization_generation():
                            self._localization_switching.clear()

                deadline = time.time() + max(1.0, BOOT_INITIAL_POSE_SUB_TIMEOUT_SEC)
                while time.time() < deadline:
                    if generation is not None and generation != self._current_localization_generation():
                        logger.info("Skipping stale pose restore request")
                        return
                    try:
                        if self.navigator.count_subscribers('initialpose') > 0:
                            break
                    except Exception:
                        pass
                    time.sleep(0.5)
                else:
                    logger.warning("Cartographer initialpose subscriber not available; skipping startup pose restore")
                    self._prepare_startup_relocalization_retry(
                        generation,
                        "startup initialpose subscriber unavailable")
                    self._mark_pose_untrusted(
                        "startup initialpose subscriber unavailable",
                        generation)
                    return

                if not self._wait_static_map_received(
                        BOOT_INITIAL_POSE_SUB_TIMEOUT_SEC,
                        generation):
                    if generation != self._current_localization_generation():
                        logger.info(
                            "Skipping stale startup static map wait")
                        return
                    logger.warning(
                        "Static map not ready; skipping startup pose restore")
                    self._prepare_startup_relocalization_retry(
                        generation, "startup static map unavailable")
                    self._mark_pose_untrusted(
                        "startup static map unavailable",
                        generation)
                    return
                time.sleep(max(0.0, BOOT_INITIAL_POSE_SETTLE_SEC))
                if generation is not None and generation != self._current_localization_generation():
                    logger.info("Skipping stale pose restore request after subscriber wait")
                    return
                validation_timeout = max(
                    self.post_goal_self_localization_timeout,
                    STARTUP_RELOCALIZATION_PROBE_TIMEOUT_SEC)

                # Cartographer may finish its automatic startup trajectory
                # before FixedDockPoseRestorer publishes an explicit initial
                # pose.  A request_id=0 result is valid startup evidence when
                # it is accepted, high quality, and remains inside the local
                # dock search region.  Consume it before publishing the older
                # configured dock seed; otherwise a correct localization can
                # be overwritten by a stale tag_0/dock calibration.
                implicit_status = None
                with self._localization_generation_lock:
                    if (
                        getattr(
                            self, '_startup_implicit_relocalization_generation',
                            None) == generation
                    ):
                        stored_implicit = getattr(
                            self, '_startup_implicit_relocalization_status', None)
                        implicit_status = (
                            dict(stored_implicit)
                            if isinstance(stored_implicit, dict) else None)
                if (
                    implicit_status is not None
                    and self._startup_implicit_relocalization_result_ok(
                        implicit_status)
                ):
                    implicit_pose = self._matched_pose_from_status(
                        implicit_status)
                    if implicit_pose is not None:
                        stable_pose = self._wait_stable_startup_dock_pose(
                            implicit_pose,
                            "implicit Cartographer dock startup localization",
                            validation_timeout, generation)
                        if stable_pose is not None:
                            logger.info(
                                "Using accepted implicit Cartographer startup "
                                "localization; skipping configured dock seed "
                                "publish: pose=(%.3f, %.3f, %.3f) score=%.3f",
                                stable_pose[0], stable_pose[1], stable_pose[2],
                                float(implicit_status.get('score', 0.0)))
                            if self._switch_to_navigation_localization_if_needed(
                                    "accepted implicit Cartographer startup "
                                    "localization", generation, stable_pose):
                                return
                        else:
                            logger.warning(
                                "Implicit Cartographer startup localization "
                                "was accepted but did not remain stable; "
                                "falling back to explicit dock-seed validation")

                scan_status, _ = self._publish_initial_pose_and_wait_status(
                    requested_pose, validation_timeout, generation)
                if generation != self._current_localization_generation():
                    logger.info(
                        "Skipping stale startup scan validation result")
                    return
                corrected_pose_ok = (
                    scan_status is not None
                    and self._scan_relocalization_status_ok(scan_status)
                )
                # The configured dock pose is the local search prior, but a
                # small physical dock/tag_0 shift is allowed.  A large rejected
                # correction becomes a candidate only after repeated matches
                # agree spatially; it is never applied from a single scan.
                dock_evidence_ok = (
                    scan_status is not None
                    and self._startup_dock_seed_consensus_ok(scan_status)
                )
                dock_candidate = (
                    None if corrected_pose_ok or dock_evidence_ok else
                    self._startup_dock_consensus_candidate())
                if dock_candidate is not None:
                    self._set_localization_mode(
                        "navigation_local_initializing",
                        NAVIGATION_LOCALIZATION_CONFIG,
                        generation)
                    if self._promote_startup_dock_candidate(
                            dock_candidate, generation,
                            "initial fixed-dock validation"):
                        return
                if not corrected_pose_ok and not dock_evidence_ok:
                    origin_score = (
                        scan_status.get('origin_score')
                        if scan_status else None)
                    logger.warning(
                        "Fixed-dock startup scan is not yet convincing: "
                        "source=%s origin_score=%s; collecting local dock "
                        "candidate consensus",
                        pose.get('source', 'auto_restore'), origin_score)
                    self._set_localization_mode(
                        "navigation_local_initializing",
                        NAVIGATION_LOCALIZATION_CONFIG,
                        generation)
                    self._prepare_startup_relocalization_retry(
                        generation, "fixed dock startup needs more scan evidence")
                    self._mark_pose_untrusted(
                        "fixed dock startup awaiting temporal scan consensus",
                        generation)
                    return
                expected_pose = (
                    self._matched_pose_from_status(scan_status)
                    if corrected_pose_ok else requested_pose)
                if expected_pose is None:
                    expected_pose = requested_pose
                stable_pose = self._wait_stable_startup_dock_pose(
                    expected_pose,
                    "fixed dock startup pose restore",
                    validation_timeout,
                    generation)
                if stable_pose is None:
                    if generation != self._current_localization_generation():
                        logger.info(
                            "Skipping stale startup pose stability failure")
                        return
                    self._set_localization_mode(
                        "navigation_local_initializing",
                        NAVIGATION_LOCALIZATION_CONFIG,
                        generation)
                    self._mark_pose_untrusted(
                        "startup pose restore did not produce a stable pose",
                        generation)
                    return
                if generation != self._current_localization_generation():
                    logger.info(
                        "Skipping stale scan-validated startup pose")
                    return
                if not self._switch_to_navigation_localization_if_needed(
                        "scan-validated fixed dock startup pose restored",
                        generation, stable_pose):
                    return
                return

            logger.warning(
                "Startup localization has no deterministic pose source; "
                "non-dock automatic global localization is disabled. "
                "Please set initial pose from map_edit before navigation.")
            self._mark_pose_untrusted(
                "startup localization requires manual initial pose",
                generation)
            ok, reason = self._check_pose_health()
            if ok:
                logger.info(
                    "Startup auto-restore skipped but map->base_link TF is healthy; "
                    "waiting for scan-validated startup relocalization evidence.")
            else:
                logger.warning(
                    "Navigation remains blocked until initial pose is set: %s", reason)
            return
        except Exception as e:
            logger.error(f"Failed to restore initial pose: {e}")
            if generation == self._current_localization_generation():
                self._mark_pose_untrusted(
                    f"startup pose restore exception: {e}",
                    generation)
        finally:
            if generation == self._current_localization_generation():
                self._pose_restore_done.set()
                self._try_recover_startup_localization_ready(
                    "startup pose restore completed")

    def _resolve_startup_pose(self):
        home_pose = self._load_home_pose_from_current_map()
        pose = self._dock_startup_pose_from_home_pose(home_pose)
        if pose:
            logger.info(
                "Startup localization always uses calibrated dock pose: "
                "x=%.3f, y=%.3f, theta=%.3f, source=%s",
                pose['x'], pose['y'], pose['theta'],
                pose.get('source', 'unknown'))
            return pose

        logger.warning(
            "Startup localization cannot resolve calibrated dock pose because "
            "the current map has no tag_0")
        return None

    def _dock_startup_pose_from_home_pose(self, home_pose):
        if not home_pose:
            return None
        x = float(home_pose['x'])
        y = float(home_pose['y'])
        theta = self._normalize_angle(float(home_pose.get('theta', 0.0)))
        source = home_pose.get('source', 'home_pose')

        dock_theta = self._normalize_angle(
            theta + (math.pi if STARTUP_DOCK_REVERSE_YAW else 0.0))
        forward = float(STARTUP_DOCK_FORWARD_OFFSET)
        lateral = float(STARTUP_DOCK_LATERAL_OFFSET)
        return {
            'x': x + math.cos(dock_theta) * forward - math.sin(dock_theta) * lateral,
            'y': y + math.sin(dock_theta) * forward + math.cos(dock_theta) * lateral,
            'theta': dock_theta,
            'source': f'dock_pose_from_{source}',
        }

    def _load_home_pose_from_current_map(self):
        if not self.navigation_manager:
            logger.warning("Navigation manager unavailable, cannot resolve current map home pose")
            return None

        map_file = self.navigation_manager.get_current_map_file()
        if not map_file:
            logger.warning("Current map file is unknown, cannot resolve current map home pose")
            return None

        point_file = os.path.splitext(map_file)[0] + ".json"
        if not os.path.exists(point_file):
            logger.warning("Point file does not exist for current map: %s", point_file)
            return None

        try:
            import json
            with open(point_file, 'r', encoding='utf-8') as f:
                data = json.load(f)
            for point in data.get('points', []):
                if self._is_home_tag(point.get('tag')):
                    return {
                        'x': float(point['x']),
                        'y': float(point['y']),
                        'theta': self._normalize_angle(float(point.get('theta', 0.0))),
                        'source': 'home_tag_0',
                    }
        except Exception as e:
            logger.error("Failed to load current map home pose from %s: %s", point_file, e)
            return None

        logger.warning("No tag_0 home pose found in %s", point_file)
        return None

    def _setup_static_map_subscription(self, map_generation=None):
        """设置静态地图订阅，用于可达性检测"""
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy

        with self._static_map_lock:
            if map_generation is None:
                map_generation = self._static_map_expected_generation
        
        # 使用 transient local QoS 以获取静态地图
        qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE
        )
        
        subscription = self.navigator.create_subscription(
            OccupancyGrid,
            '/map',
            lambda msg, generation=map_generation:
                self._static_map_callback(msg, generation),
            qos
        )
        with self._static_map_lock:
            stale_subscription = (
                map_generation != self._static_map_expected_generation)
            if not stale_subscription:
                self._static_map_subscription = subscription
        if stale_subscription:
            try:
                self.navigator.destroy_subscription(subscription)
            except Exception:
                pass
            return
        logger.info("Subscribed to /map topic for static map reachability checking")

    def _setup_motion_state_subscriptions(self):
        self.navigator.create_subscription(
            String, '/navigation/motion_safety', self._motion_safety_callback, 10)
        self.navigator.create_subscription(Twist, '/cmd_vel', self._cmd_vel_callback, 10)
        self.navigator.create_subscription(String, '/alarm_state', self._alarm_state_callback, 10)
        self.navigator.create_subscription(
            String, '/localization_drift_diagnostics',
            self._localization_drift_callback, 10)
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        wheel_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.navigator.create_subscription(
            Odometry, '/odom', self._odom_callback, wheel_qos)
        self.navigator.create_subscription(
            Odometry, '/wheel_odom', self._wheel_odom_callback, wheel_qos)
        for topic in (
            '/navigate_to_pose/_action/status',
            '/follow_path/_action/status',
            '/follow_waypoints/_action/status',
            '/spin/_action/status',
            '/backup/_action/status',
            '/drive_on_heading/_action/status',
        ):
            action_name = topic.split('/')[1]
            self.navigator.create_subscription(
                GoalStatusArray,
                topic,
                lambda msg, name=action_name: self._action_status_callback(name, msg),
                10
            )
        logger.info("Subscribed to motion/action topics for robot state synthesis")

    def _motion_safety_callback(self, msg):
        try:
            payload = json.loads(msg.data)
            if (not isinstance(payload, dict) or not isinstance(payload.get('blocked'), bool) or
                    not isinstance(payload.get('reason'), str) or
                    not isinstance(payload.get('stamp'), (int, float)) or
                    not math.isfinite(payload['stamp']) or
                    not -0.05 <= time.time() - payload['stamp'] <= 1.0):
                return
            with self._scan_lock:
                self._motion_safety_status = dict(payload, received=time.monotonic())
        except (ValueError, TypeError):
            return

    def _setup_scan_subscription(self):
        from rclpy.qos import qos_profile_sensor_data
        self.navigator.create_subscription(
            LaserScan,
            '/scan',
            self._scan_callback,
            qos_profile_sensor_data
        )
        logger.info("Subscribed to /scan for stuck recovery side-clearance decisions")

    def _localization_drift_status_callback(self, msg):
        try:
            status = json.loads(msg.data)
            if not isinstance(status, dict):
                return
        except Exception:
            return
        with self._drift_status_lock:
            self._drift_status = status
            self._drift_status_time = time.time()

    def _localization_drift_status_snapshot(self):
        with self._drift_status_lock:
            status = dict(self._drift_status) if isinstance(self._drift_status, dict) else None
            stamp = self._drift_status_time
        if status is None:
            return {
                'available': False,
                'age_sec': None,
                'classification': ['NOT_READY'],
            }
        status['available'] = True
        status['age_sec'] = max(0.0, time.time() - stamp)
        status['fresh'] = status['age_sec'] <= 3.0
        return status

    def _relocalization_status_callback(self, msg):
        try:
            status = json.loads(msg.data)
            if not isinstance(status, dict):
                raise ValueError("relocalization status must be a JSON object")
            phase = status.get('phase')
            if phase not in ('started', 'result'):
                raise ValueError("relocalization phase is invalid")
            status['trajectory_id'] = int(status['trajectory_id'])
            status['request_id'] = int(status.get('request_id', 0))
            if status['request_id'] < 0:
                raise ValueError("relocalization request_id is invalid")
            if not isinstance(status.get('requested_pose'), dict):
                raise ValueError("requested_pose is missing")
            if phase == 'result':
                if not isinstance(status.get('matched_pose'), dict):
                    raise ValueError("matched_pose is missing")
                for key in (
                        'score', 'origin_score',
                        'correction_distance', 'correction_yaw'):
                    status[key] = float(status[key])
            status['_received_monotonic'] = time.monotonic()
        except (KeyError, TypeError, ValueError, json.JSONDecodeError) as error:
            logger.warning("Invalid Cartographer relocalization status: %s", error)
            return

        with self._localization_generation_lock:
            request_contexts = getattr(
                self, '_relocalization_request_context', None)
            if request_contexts is None:
                request_context = (
                    None if status['request_id'] == 0 else {
                        'generation': self._localization_generation,
                        'source': getattr(
                            self, '_localization_source', 'unknown'),
                    })
            else:
                request_context = request_contexts.get(
                    status['request_id'])
            implicit_startup = False
            if (
                request_context is None
                and phase == 'result'
                and status['request_id'] == 0
                and self._startup_implicit_relocalization_result_ok(status)
            ):
                request_context = {
                    'generation': self._localization_generation,
                    'source': 'implicit_startup_localization',
                }
                implicit_startup = True
            request_is_current = (
                request_context is not None
                and request_context.get('generation') ==
                self._localization_generation)
            if not request_is_current:
                logger.info(
                    "Ignoring stale relocalization %s: request=%s",
                    phase, status['request_id'])
                return
            with self._relocalization_condition:
                if phase == 'started':
                    # Cartographer trajectory IDs restart from zero when its
                    # process restarts. A started event establishes the
                    # current ID epoch; result events never move it alone.
                    self._latest_relocalization_trajectory_id = (
                        status['trajectory_id'])
                    self._last_relocalization_started = status
                else:
                    self._last_relocalization_status = status
                    self._last_relocalization_diagnostic = dict(status)
                    self._last_relocalization_diagnostic['source'] = (
                        request_context.get('source', 'unknown'))
                    if implicit_startup:
                        self._startup_implicit_relocalization_status = dict(status)
                        self._startup_implicit_relocalization_generation = (
                            self._localization_generation)
                self._relocalization_condition.notify_all()
        if phase == 'started':
            logger.info(
                "Cartographer relocalization started: trajectory=%d",
                status['trajectory_id'])
            return
        logger.info(
            "Cartographer relocalization result: trajectory=%s accepted=%s "
            "score=%.3f correction=(%.3fm, %.3frad) reason=%s",
            status.get('trajectory_id'),
            status.get('accepted'),
            float(status.get('score', 0.0)),
            float(status.get('correction_distance', 0.0)),
            float(status.get('correction_yaw', 0.0)),
            status.get('reason', 'unknown'))
        if implicit_startup:
            matched_pose = self._matched_pose_from_status(status)
            logger.info(
                "Accepted implicit Cartographer startup localization evidence: "
                "trajectory=%s matched_pose=%s score=%.3f",
                status.get('trajectory_id'), matched_pose,
                float(status.get('score', 0.0)))
            # FixedDockPoseRestorer consumes this result after the static map
            # is ready. Do not start another old-seed probe here.
            return
        self._try_recover_startup_localization_ready(
            "Cartographer relocalization result")

    def _depth_status_callback(self, msg):
        try:
            status = json.loads(msg.data)
            if not isinstance(status, dict):
                raise ValueError("depth status must be a JSON object")
        except (TypeError, ValueError, json.JSONDecodeError) as error:
            logger.warning("Invalid depth obstacle status: %s", error)
            return

        pipeline_ready = None
        if 'pipeline_ready' in status:
            pipeline_ready = status.get('pipeline_ready') is True
        elif 'healthy' in status:
            pipeline_ready = status.get('healthy') is True

        with self._depth_status_lock:
            previous_ready = self._depth_pipeline_ready
            self._depth_status = status
            self._depth_status_time = time.monotonic()
            self._depth_pipeline_ready = pipeline_ready

        if pipeline_ready is not None and pipeline_ready != previous_ready:
            if pipeline_ready:
                logger.info("DEPTH_STATUS_TRANSITION ready=false->true reason=pipeline_ready")
            else:
                reason = "pipeline_not_ready"
                if isinstance(status, dict):
                    if status.get('input_ready') is False:
                        reason = "input_not_ready"
                    elif status.get('output_ready') is False:
                        reason = "output_not_ready"
                    elif status.get('tf_ready') is False:
                        reason = "tf_not_ready"
                logger.warning(
                    "DEPTH_STATUS_TRANSITION ready=true->false reason=%s", reason)

    def _depth_status_snapshot(self):
        with self._depth_status_lock:
            status = (
                dict(self._depth_status) if isinstance(self._depth_status, dict)
                else None)
            status_time = self._depth_status_time
        status_age = (
            time.monotonic() - status_time
            if status_time > 0.0 else float('inf')
        )
        return status, status_age

    def _depth_status_detail(self, error_code):
        status, status_age = self._depth_status_snapshot()
        detail = {
            'error': error_code,
            'status_age': round(status_age, 3) if math.isfinite(status_age) else None,
            'require_depth_obstacles': self.require_depth_obstacles,
        }
        if not isinstance(status, dict):
            detail['reason'] = 'missing'
            return detail

        for key in (
            'pipeline_ready', 'healthy', 'input_ready', 'output_ready', 'tf_ready',
            'clear_scene_ok', 'obstacle_detected', 'front_obstacle_detected',
            'input_hz', 'output_hz', 'last_input_age', 'last_output_age',
            'output_points', 'front_corridor_points', 'closest_x', 'active_topic',
        ):
            if key in status:
                detail[key] = status.get(key)

        if error_code == 'depth_obstacles_not_ready':
            if status_age > DEPTH_STATUS_MAX_AGE:
                detail['reason'] = 'stale'
            elif status.get('pipeline_ready') is False or status.get('healthy') is False:
                detail['reason'] = 'pipeline_not_ready'
            else:
                detail['reason'] = 'not_ready'
        elif error_code == 'depth_false_obstacle':
            detail['reason'] = 'false_obstacle'
        return detail

    def _is_depth_obstacle_ready(self):
        return self._depth_obstacle_error() is None

    def _depth_obstacle_error(self):
        status, status_age = self._depth_status_snapshot()
        return depth_obstacle_status_error(
            self.require_depth_obstacles,
            status,
            status_age,
            max_age=DEPTH_STATUS_MAX_AGE,
            max_front_corridor_points=(
                DEPTH_SANITY_FRONT_CORRIDOR_MAX_POINTS),
            min_closest_x=DEPTH_SANITY_CLOSEST_X_MIN,
            require_clear_on_start=DEPTH_SANITY_REQUIRE_CLEAR_ON_START,
        )

    def _depth_required_navigation_error(self):
        error = self._depth_obstacle_error()
        if error is None:
            return None
        depth_status = self._depth_status_detail(error)
        if error == 'depth_false_obstacle':
            logger.error("DEPTH_FALSE_OBSTACLE reject navigation request")
            return jsonify({
                'accepted': False,
                'error': 'depth_false_obstacle',
                'message': (
                    'Depth obstacle filter reports obstacles in front '
                    'corridor in clear-scene sanity gate'),
                'depth_status': depth_status,
            }), 503
        logger.error(
            "DEPTH_REQUIRED_NOT_READY reject navigation request reason=%s age=%s",
            depth_status.get('reason'),
            depth_status.get('status_age'))
        return jsonify({
            'accepted': False,
            'error': 'depth_obstacles_not_ready',
            'message': '/depth_obstacle_filter/status pipeline is required but not ready',
            'depth_status': depth_status,
        }), 503

    def _scan_callback(self, msg):
        with self._scan_lock:
            self._last_scan = msg
            self._last_scan_time = time.time()
            self._last_scan_monotonic = time.monotonic()
            self._scan_generation += 1

    def _cmd_vel_callback(self, msg):
        linear = float(msg.linear.x)
        angular = float(msg.angular.z)
        if abs(linear) < 0.003 and abs(angular) < 0.01:
            return
        with self._motion_lock:
            self._last_cmd_vel_time = time.time()
            self._last_cmd_vel = (linear, angular)

    def _odom_callback(self, msg):
        with self._odom_lock:
            self._latest_odom = msg
            self._latest_odom_time = time.monotonic()
            self._retrace_trail.observe(msg, self._latest_odom_time, time.time())

    def _alarm_state_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except (TypeError, ValueError, json.JSONDecodeError):
            return
        urgent_stop = data.get("urgent_stop", {}).get("value")
        if urgent_stop in (0, 1):
            self._bag_recorder.emergency(urgent_stop == 0)
        if any(data.get(key, {}).get("value") == 0
               for key in ("urgent_stop", "front_collision", "back_collision")):
            self.task_manager.emergency_stop()
        try:
            raw_value = int(data.get("charge_state", {}).get("value"))
        except (TypeError, ValueError):
            return
        if raw_value == -1:
            return
        if raw_value not in (0, 1):
            logger.warning("Ignoring unknown charge_state value from /alarm_state: %s", raw_value)
            return
        with self._charge_signal_lock:
            was_active = self._charge_signal_active is True
            self._charge_signal_active = (raw_value == 0)
            self._charge_signal_time = time.monotonic()
            if raw_value == 0:
                self._dock_departure_pending = True
                if not was_active:
                    self._charge_contact_edge_time = self._charge_signal_time
        self._bag_recorder.charge(raw_value == 0)

    def _localization_drift_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except (TypeError, ValueError, json.JSONDecodeError):
            return
        with self._localization_drift_lock:
            self._latest_localization_drift = data
            self._latest_localization_drift_time = time.monotonic()

    def _localization_drift_health(self, require_good=False):
        """Return generic drift-monitor health when a fresh sample exists."""
        with self._localization_drift_lock:
            data = self._latest_localization_drift
            received_at = self._latest_localization_drift_time
        if not data or received_at <= 0.0:
            return True, 'drift monitor unavailable'
        age = time.monotonic() - received_at
        if age > LOCALIZATION_DRIFT_STATUS_MAX_AGE_SEC:
            return True, f'drift monitor stale ({age:.2f}s)'
        health = str(data.get('pose_health', 'UNKNOWN')).upper()
        classes = data.get('classification') or []
        detail = ','.join(str(item) for item in classes) or health
        if health == 'CRITICAL':
            return False, f'localization drift monitor critical: {detail}'
        if require_good and health not in {'GOOD', 'OK'}:
            return False, f'localization drift monitor not stable: {health} {detail}'
        return True, f'drift monitor {health}: {detail}'

    def _check_navigation_pose_health(self, require_good=False):
        ok, reason = self._check_pose_health()
        if not ok:
            return False, reason
        drift_ok, drift_reason = self._localization_drift_health(
            require_good=require_good)
        if not drift_ok:
            return False, drift_reason
        return True, reason

    def _charge_contact_since(self, started_at):
        """本次动作开始后是否出现过充电接触上升沿。"""
        with self._charge_signal_lock:
            edge = self._charge_contact_edge_time
        return float(edge) >= float(started_at)

    def _is_charge_signal_active(self, max_age=None):
        with self._charge_signal_lock:
            active = self._charge_signal_active is True
            received_at = self._charge_signal_time
        if not active:
            return False
        if max_age is None:
            return True
        return (
            time.monotonic() - received_at <= max(0.0, float(max_age))
        )

    def _charge_signal_status(self):
        """返回三态充电信号：True、False 或尚未收到信号时的 None。"""
        with self._charge_signal_lock:
            return self._charge_signal_active

    def _action_status_callback(self, action_name, msg):
        active_statuses = {
            GoalStatus.STATUS_ACCEPTED,
            GoalStatus.STATUS_EXECUTING,
            GoalStatus.STATUS_CANCELING,
        }
        has_active_goal = any(
            status.status in active_statuses for status in msg.status_list
        )
        with self._motion_lock:
            if has_active_goal:
                self._active_action_until[action_name] = time.time() + 1.5
            else:
                self._active_action_until.pop(action_name, None)

    def _setup_log_subscription(self):
        """订阅 ROS2 系统日志以实现穿透监控"""
        from rcl_interfaces.msg import Log
        self.navigator.create_subscription(
            String, '/controller_server/navigation_data_health',
            self._nav2_consumer_health_callback, 10)
        for name in ('local', 'global'):
            self.navigator.create_subscription(
                String, f'/{name}_costmap/navigation_data_health',
                lambda msg, key=name: self._nav2_costmap_callback(key, msg), 10)
        self.navigator.create_subscription(
            Log,
            '/rosout',
            self._rosout_callback,
            10
        )
        logger.info("Subscribed to /rosout for log penetration")

    def _nav2_consumer_health_callback(self, msg):
        try:
            self._nav2_data_monitor.consumer_update(json.loads(msg.data))
        except (TypeError, ValueError):
            logger.warning('控制器数据健康消息格式无效')

    def _nav2_costmap_callback(self, name, msg):
        try:
            payload = json.loads(msg.data)
            stamp = payload['stamp']
            if (not isinstance(stamp, (int, float)) or not math.isfinite(stamp) or
                    not isinstance(payload.get('costmap_current'), bool) or
                    not isinstance(payload.get('tf_ready'), bool)):
                return
            self._nav2_data_monitor.map_update(
                name, stamp, stamp, current=payload['costmap_current'],
                tf_ready=payload['tf_ready'])
        except (TypeError, ValueError, KeyError):
            logger.warning('代价地图消费链健康消息格式无效: %s', name)

    def _nav2_pipeline_health(self, after=None):
        snapshot = self._nav2_data_monitor.snapshot(after=after)
        return snapshot['ready'], snapshot['reason']

    def _nav2_failure_kind(self):
        return self._nav2_data_monitor.failure_kind()

    def _rosout_callback(self, msg):
        """日志过滤逻辑"""
        kind = self._nav2_data_monitor.fault(msg.name, msg.msg)
        if kind:
            with self._log_lock:
                self._last_nav2_fault = {
                    'received_at': time.time(), 'node': msg.name,
                    'kind': kind, 'message': msg.msg}
        if (msg.level >= 40 and ('lifecycle' in msg.name or 'nav' in msg.name) and
                any(word in msg.msg.lower()
                                   for word in ('heartbeat', 'bond', 'critical failure'))):
            with self._log_lock:
                self._last_nav2_fault = {
                    'received_at': time.time(), 'node': msg.name, 'message': msg.msg}
        # 过滤级别：只保留 WARN(30) 及以上，或者包含特定业务关键词的消息
        # rcl_interfaces.msg.Log.WARN = 30, ERROR = 40, FATAL = 50
        is_important = msg.level >= 30
        
        # 也可以通过关键词过滤业务逻辑（比如机器人任务状态）
        business_keywords = ["Navigator", "Docking", "Mapping", "SlamProcess"]
        is_business = any(kw in msg.name or kw in msg.msg for kw in business_keywords)

        if is_important or is_business:
            # 屏蔽过于频繁的噪音节点 (若有)
            if "cartographer" in msg.name.lower() and msg.level < 40:
                return

            timestamp = time.strftime("%H:%M:%S")
            level_str = "WARN" if msg.level == 30 else "ERROR" if msg.level >= 40 else "INFO"
            log_line = f"[{timestamp}] [{level_str}] [{msg.name}]: {msg.msg}"
            
            with self._log_lock:
                self.log_buffer.append(log_line)
                if len(self.log_buffer) > self.max_log_count:
                    self.log_buffer.pop(0)

    def _static_map_callback(self, msg, map_generation=None):
        """静态地图回调函数"""
        try:
            with self._static_map_lock:
                if map_generation is None:
                    map_generation = self._static_map_expected_generation
                if map_generation != self._static_map_expected_generation:
                    logger.info(
                        "Ignoring stale static map callback: received=%s expected=%s",
                        map_generation, self._static_map_expected_generation)
                    return
                # 提取地图信息
                map_info = {
                    'width': msg.info.width,
                    'height': msg.info.height,
                    'resolution': msg.info.resolution,
                    'origin': {
                        'position': {
                            'x': msg.info.origin.position.x,
                            'y': msg.info.origin.position.y,
                            'z': msg.info.origin.position.z
                        }
                    }
                }
                
                # 设置静态地图数据
                self.static_map_checker.set_map(list(msg.data), map_info)
                self._static_map_received = True
                self._static_map_received_generation = map_generation
                logger.info(f"Static map received: {msg.info.width}x{msg.info.height}, resolution={msg.info.resolution}")
        except Exception as e:
            logger.exception("Error processing static map: %s", e)
            return
        callback = getattr(self, '_on_static_map_ready', None)
        if callback is not None:
            callback(map_generation)

    def _global_ros_spin(self):
        """替代 DockingClient 里的独立 spin，统一由一个执行器管理"""
        try:
            logger.info("Global ROS Executor started.")
            self.executor.spin()
        except Exception as e:
            if self._shutdown_requested.is_set():
                logger.info("Global ROS Executor stopped during shutdown: %s", e)
                return
            reason = f'ROS executor failed: {e}'
            with self._executor_state_lock:
                self._executor_failure_reason = reason
                self._executor_failed.set()
            self._navigation_localization_ready.clear()
            self._mark_pose_untrusted(reason)
            logger.exception("Global ROS Executor failed")
            try:
                self.task_manager._set_navigation_failure(
                    'ROS_EXECUTOR_FAILED', reason)
                self.task_manager.cancel()
            except Exception:
                logger.exception("Failed to cancel task after ROS executor failure")
            callback = self._executor_failure_callback
            if callback is not None:
                callback()

    # 录制细节由独立模块处理，导航只提供生命周期和关联任务信息。
    def _start_bag_record(self, task_label="task", topics=None, diagnostic=False):
        context = {'build_id': NAVIGATION_BUILD_ID,
                   **(self.task_manager.get_task_result() or {})}
        path = self._bag_recorder.start(task_label, context=context, topics=topics)
        if diagnostic:
            self._bag_recorder.result("FAILED", {"diagnostic": task_label, **context})
        return path

    def _stop_bag_record(self):
        context = self.task_manager.get_task_result() or {}
        self._bag_recorder.result(str(context.get("status", "UNKNOWN")), context)
        self._bag_recorder.stop(context)

    # --- 状态与任务管理 ---

    def _set_navigation_phase(self, phase):
        with self._navigation_status_lock:
            self._navigation_phase = phase

    def _publish_velocity_owner(self):
        manager = getattr(self, 'task_manager', None)
        owner = getattr(manager, '_velocity_owner', 'idle')
        if owner in {'alignment', 'escape'}:
            if time.monotonic() - getattr(manager, '_velocity_owner_time', 0.0) > 0.5:
                owner = 'idle'
            if owner == 'escape' and (not manager.active.is_set() or manager._cancel_requested.is_set()):
                owner = 'idle'
        elif owner in {'controller', 'recovery'}:
            if manager is None or not manager.active.is_set() or manager._cancel_requested.is_set():
                owner = 'idle'
        if getattr(self, '_docking_collision_bypass_active', False):
            owner = 'docking'
        message = String()
        message.data = owner
        self.velocity_owner_pub.publish(message)

    def _record_navigation_finished(self, result, mode=None):
        result_name = result.name if isinstance(result, TaskResult) else str(result)
        with self._navigation_status_lock:
            self._last_navigation_result = result_name
            self._last_navigation_finished_at = time.time()
            self._navigation_phase = "idle"
        mode_label = mode if mode else "unknown"
        logger.info(
            "Navigation finished (%s): %s — use /nav_state for authoritative task status",
            mode_label,
            result_name)

    def _get_navigation_status_snapshot(self):
        with self._navigation_status_lock:
            return {
                "phase": self._navigation_phase,
                "last_result": self._last_navigation_result,
                "last_finished_at": self._last_navigation_finished_at,
            }

    def _get_motion_snapshot(self):
        now = time.time()
        with self._motion_lock:
            self._active_action_until = {
                name: until
                for name, until in self._active_action_until.items()
                if until >= now
            }
            active_actions = sorted(self._active_action_until.keys())
            linear, angular = self._last_cmd_vel
            cmd_vel_active = (
                now - self._last_cmd_vel_time <= 1.0 and
                (abs(linear) >= 0.003 or abs(angular) >= 0.01)
            )
        return {
            "active_actions": active_actions,
            "nav_action_active": any(
                name in active_actions
                for name in ("navigate_to_pose", "follow_path", "follow_waypoints")
            ),
            "motion_action_active": bool(active_actions),
            "cmd_vel_active": cmd_vel_active,
            "cmd_vel": {"linear_x": linear, "angular_z": angular},
        }

    def _set_docking_collision_bypass(self, enabled, reason=""):
        enabled = bool(enabled)
        if self._docking_collision_bypass_active == enabled:
            return
        self._docking_collision_bypass_active = enabled
        msg = Bool()
        msg.data = enabled
        for _ in range(3):
            self.docking_collision_bypass_pub.publish(msg)
            time.sleep(0.02)
        logger.warning(
            "docking_collision_bypass = %s%s",
            str(enabled).lower(),
            f" ({reason})" if reason else "")

    def _set_state(self, state: RobotState):
        if state == RobotState.ERROR:
            motion = self._get_motion_snapshot()
            if not motion["motion_action_active"] and not motion["cmd_vel_active"]:
                logger.info("Robot is stopped; normalizing ERROR state to IDLE")
                state = RobotState.IDLE
        with self._state_lock:
            logger.info(f"Robot State {self._current_state.value} -> {state.value}")
            self._current_state = state

    def _resolve_operational_state(self, motion=None) -> RobotState:
        """Derive user-visible state from http_server task lifecycle, not each Nav2 action."""
        if motion is None:
            motion = self._get_motion_snapshot()

        with self._state_lock:
            internal = self._current_state

        now = time.time()
        docking_status = self.docking_client.get_status() if self.docking_client else None
        charge_signal_active = self._is_charge_signal_active()
        nav_task_active = self._nav_task_active.is_set()
        nav_phase = self._get_navigation_status_snapshot()["phase"]

        if internal == RobotState.CANCELLING:
            return RobotState.CANCELLING

        if internal == RobotState.DOCKING or docking_status in {"APPROACHING", "ROTATING", "DOCKING"}:
            return RobotState.DOCKING

        if internal == RobotState.LEAVING_CHARGER or docking_status == "LEAVE_CHARGER":
            if now < self._leaving_charger_display_until:
                return RobotState.LEAVING_CHARGER
            if nav_task_active or motion["nav_action_active"] or motion["cmd_vel_active"]:
                return RobotState.NAVIGATING
            return RobotState.IDLE

        # Task thread owns lifecycle: one Nav2 Goal succeeded != whole navigation done.
        if nav_task_active:
            return RobotState.NAVIGATING

        if charge_signal_active or docking_status == "CHARGING":
            return RobotState.CHARGING

        if internal in (RobotState.WAITING_NAV2, RobotState.ERROR):
            return internal

        # Task finished: ignore stale Nav2 action status or residual cmd_vel.
        return RobotState.IDLE

    def _sync_idle_or_charging_state(self):
        docking_status = self.docking_client.get_status() if self.docking_client else None
        if self._is_charge_signal_active() or docking_status == "CHARGING":
            self._set_state(RobotState.CHARGING)
        else:
            self._set_state(RobotState.IDLE)

    def _get_internal_state_value(self):
        with self._state_lock:
            return self._current_state.value

    def _get_state(self) -> RobotState:
        return self._resolve_operational_state()

    def _dock_clearance_fallback_required(self):
        home_pose = self._load_home_pose_from_current_map()
        if not home_pose:
            return False
        try:
            current_pose = self.navigator.getCurrentPose()
        except Exception as e:
            logger.warning("Dock clearance fallback cannot read current pose: %s", e)
            return False
        return is_near_docked_pose(
            current_pose,
            home_pose,
            self.queue_home_proximity_distance,
            DOCK_CLEARANCE_YAW_TOLERANCE)

    def _ensure_undocked(self):
        """Drive clear of the dock before handing the task to Nav2."""
        docking_status = self.docking_client.get_status() if self.docking_client else None
        if docking_status == "LEAVE_CHARGER":
            logger.warning(
                "Navigation departure rejected because the auto-docking "
                "controller already owns LEAVE_CHARGER; retry after it finishes.")
            return False

        charge_signal_active = self._is_charge_signal_active(
            max_age=DOCK_CLEARANCE_CHARGE_SIGNAL_MAX_AGE)
        with self._charge_signal_lock:
            departure_pending = self._dock_departure_pending
        near_dock = self._dock_clearance_fallback_required()
        direct_clearance_required = (
            departure_pending or
            charge_signal_active or
            near_dock
        )
        if not direct_clearance_required:
            if docking_status == "CHARGING":
                logger.warning(
                    "Ignoring stale CHARGING status away from the dock because "
                    "the live charge signal is inactive.")
            return True

        max_distance = max(0.0, DOCK_CLEARANCE_MAX_DISTANCE)
        completion_distance = min(
            max_distance, max(0.0, DOCK_CLEARANCE_MIN_DISTANCE))
        if max_distance <= 1e-3:
            logger.error("Dock departure distance limit must be greater than zero.")
            return False
        distance = min(
            max_distance,
            max(completion_distance, self.queue_departure_distance))
        speed = max(0.03, abs(DOCK_CLEARANCE_SPEED))
        logger.info(
            "Dock departure started: drive forward up to %.2f m; "
            "complete after %.2f m without timeout.",
            distance, completion_distance)
        self._leaving_charger_display_until = time.time() + max(
            0.0, LEAVE_CHARGER_DISPLAY_SEC)
        self._set_state(RobotState.LEAVING_CHARGER)
        departed = self._direct_forward(
            distance, speed, "Dock safety clearance",
            completion_distance=completion_distance,
            timeout_enabled=False,
            use_odom=True)
        if departed:
            with self._charge_signal_lock:
                self._dock_departure_pending = False
        return departed

    @staticmethod
    def _normalize_angle(theta):
        return math.atan2(math.sin(theta), math.cos(theta))

    @staticmethod
    def _distance_xy(x1, y1, x2, y2):
        return math.hypot(x2 - x1, y2 - y1)

    @staticmethod
    def _approach_bearing(from_x, from_y, to_x, to_y, fallback_theta):
        dx = float(to_x) - float(from_x)
        dy = float(to_y) - float(from_y)
        if dx * dx + dy * dy < 1e-10:
            return NavigationServer._normalize_angle(float(fallback_theta))
        return math.atan2(dy, dx)

    def _map_bounds_contains(self, x, y):
        with self._static_map_lock:
            if not self._static_map_received:
                return True
            width = int(self.static_map_checker.width)
            height = int(self.static_map_checker.height)
            resolution = float(self.static_map_checker.resolution)
            origin_x = float(self.static_map_checker.origin_x)
            origin_y = float(self.static_map_checker.origin_y)
        if width <= 0 or height <= 0 or resolution <= 0.0:
            return True
        margin = max(0.0, self.pose_health_map_margin_m)
        min_x = origin_x - margin
        min_y = origin_y - margin
        max_x = origin_x + width * resolution + margin
        max_y = origin_y + height * resolution + margin
        return (min_x <= x <= max_x) and (min_y <= y <= max_y)

    def _check_pose_health(self):
        try:
            if not self.navigator.tf_buffer.can_transform('map', 'base_link', rclpy.time.Time()):
                return False, "TF map->base_link unavailable"
            transform = self.navigator.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.1))
            tf_stamp = transform.header.stamp.sec + transform.header.stamp.nanosec * 1e-9
            tf_age = time.time() - tf_stamp
            if tf_age > self.pose_health_max_tf_age_sec:
                return False, f"TF map->base_link is stale ({tf_age:.2f}s)"
            x, y, _ = self.navigator.getCurrentPose()
            if not all(math.isfinite(v) for v in (x, y)):
                return False, "Pose has non-finite coordinates"
            if not self._map_bounds_contains(x, y):
                return False, f"Pose out of map bounds ({x:.2f}, {y:.2f})"

            now = time.time()
            if self._last_pose_health_sample is not None:
                last_x, last_y, last_t = self._last_pose_health_sample
                dt = max(1e-3, now - last_t)
                jump = self._distance_xy(x, y, last_x, last_y)
                speed = jump / dt
                if jump > self.pose_health_max_jump_m and speed > self.pose_health_max_speed_mps:
                    self._pose_health_jump_count += 1
                    self._last_pose_health_sample = (x, y, now)
                    if self._pose_health_jump_count < self.pose_health_max_consecutive_jumps:
                        logger.warning(
                            "Pose jump filtered as transient Cartographer correction: "
                            "%.2fm at %.2fm/s (%d/%d)",
                            jump, speed,
                            self._pose_health_jump_count,
                            self.pose_health_max_consecutive_jumps)
                        return True, ""
                    return False, (
                        f"Pose jump too large ({jump:.2f}m at {speed:.2f}m/s, "
                        f"count={self._pose_health_jump_count}/{self.pose_health_max_consecutive_jumps})")
            self._pose_health_jump_count = 0
            self._last_pose_health_sample = (x, y, now)
            return True, ""
        except Exception as e:
            return False, f"Pose health check exception: {e}"

    def _start_startup_relocalization_probe(self, generation, context):
        with self._localization_generation_lock:
            if generation != self._localization_generation:
                return False
            expected_pose = self._startup_relocalization_seed_pose
        if expected_pose is None:
            logger.debug(
                "Startup relocalization probe deferred after %s: "
                "fixed dock seed is unavailable",
                context)
            return False
        with self._static_map_lock:
            static_map_ready = (
                self._static_map_received
                and self._static_map_received_generation ==
                self._static_map_expected_generation)
        if not static_map_ready:
            logger.debug(
                "Startup relocalization probe deferred after %s: "
                "static map is unavailable",
                context)
            return False
        try:
            if self.navigator.count_subscribers('initialpose') <= 0:
                logger.debug(
                    "Startup relocalization probe deferred after %s: "
                    "initialpose subscriber unavailable",
                    context)
                return False
        except Exception as error:
            logger.debug(
                "Startup relocalization subscriber check failed after %s: %s",
                context, error)
            return False

        with self._localization_generation_lock:
            if generation != self._localization_generation:
                return False
            if expected_pose != self._startup_relocalization_seed_pose:
                return False
            if (
                self._manual_relocalization_required
                or self._localization_switching.is_set()
                or self._navigation_localization_ready.is_set()
                or self._startup_relocalization_request_id is not None
            ):
                return False
            now = time.monotonic()
            if now < self._startup_relocalization_retry_after_monotonic:
                return False
            if (
                self._startup_relocalization_probe_attempts >=
                STARTUP_RELOCALIZATION_PROBE_MAX_ATTEMPTS
            ):
                if self._startup_relocalization_retry_after_monotonic <= 0.0:
                    self._startup_relocalization_retry_after_monotonic = (
                        now +
                        STARTUP_RELOCALIZATION_PROBE_RETRY_COOLDOWN_SEC)
                    if not self._startup_relocalization_probe_exhausted_logged:
                        logger.warning(
                            "Startup relocalization probe exhausted after %d "
                            "attempts; retrying automatically after %.1fs",
                            self._startup_relocalization_probe_attempts,
                            STARTUP_RELOCALIZATION_PROBE_RETRY_COOLDOWN_SEC)
                        self._startup_relocalization_probe_exhausted_logged = (
                            True)
                    return False
                logger.info(
                    "Startup relocalization probe resumes after cooldown")
                self._startup_relocalization_probe_attempts = 0
                self._startup_relocalization_probe_exhausted_logged = False
            if self._startup_relocalization_probe_exhausted_logged:
                logger.info(
                    "Startup relocalization probe resumes after cooldown")
                self._startup_relocalization_probe_exhausted_logged = False
            self._startup_relocalization_retry_after_monotonic = 0.0
            status = self._get_localization_status()
            if (
                status.get('mode') != 'navigation_local_initializing'
                or status.get('config') != NAVIGATION_LOCALIZATION_CONFIG
            ):
                return False

            with self._relocalization_condition:
                self._last_relocalization_started = None
                self._last_relocalization_status = None
                self._latest_relocalization_trajectory_id = -1
            self._startup_relocalization_started_monotonic = time.monotonic()
            self._startup_relocalization_expected_pose = expected_pose
            self._startup_relocalization_request_id = -1
            self._startup_relocalization_probe_attempts += 1
            try:
                request_id = int(
                    self.navigator.setInitialPoseByPoint(*expected_pose))
                if request_id <= 0:
                    raise ValueError("initial pose publisher returned no request id")
            except Exception as error:
                self._startup_relocalization_started_monotonic = None
                self._startup_relocalization_expected_pose = None
                self._startup_relocalization_request_id = None
                logger.warning(
                    "Startup relocalization probe failed after %s: %s",
                    context, error)
                return False
            self._startup_relocalization_request_id = request_id
            request_contexts = getattr(
                self, '_relocalization_request_context', None)
            if request_contexts is None:
                request_contexts = {}
                self._relocalization_request_context = request_contexts
            request_contexts[request_id] = {
                'generation': generation,
                'source': 'fixed_dock_startup',
            }
            while len(request_contexts) > 32:
                request_contexts.pop(next(iter(request_contexts)))
            self._last_pose_health_sample = None

        logger.info(
            "Startup relocalization probe requested after %s: "
            "request=%d pose=(%.3f, %.3f, %.3f)",
            context, request_id, *expected_pose)
        return True

    def _try_recover_startup_localization_ready(self, context):
        if (
            self._manual_relocalization_required
            or self._localization_switching.is_set()
        ):
            return False
        if self._navigation_localization_ready.is_set():
            return True
        if not self._pose_restore_done.is_set():
            return False

        status = self._get_localization_status()
        if (
            status.get('mode') != 'navigation_local_initializing'
            or status.get('config') != NAVIGATION_LOCALIZATION_CONFIG
        ):
            return False

        current_generation = self._current_localization_generation()
        if self._startup_relocalization_generation != current_generation:
            return False
        expected_request_id = self._startup_relocalization_request_id
        expected_pose = self._startup_relocalization_expected_pose
        if expected_request_id is None:
            self._start_startup_relocalization_probe(
                current_generation, context)
            return False
        if expected_request_id <= 0 or expected_pose is None:
            return False
        # A fresh TF alone can be a default/ambiguous Cartographer pose.
        # Require scan-validated evidence for the request sent by this
        # startup generation; delayed results from an older process do not
        # carry the current request id and cannot unlock navigation.
        started_at = self._startup_relocalization_started_monotonic
        with self._relocalization_condition:
            relocalization_started = self._last_relocalization_started
            relocalization = self._last_relocalization_status
            latest_trajectory = self._latest_relocalization_trajectory_id

        def _evidence_matches(started, result, trajectory_id):
            started_received_at = (
                started.get('_received_monotonic', 0.0)
                if started else 0.0)
            result_received_at = (
                result.get('_received_monotonic', 0.0)
                if result else 0.0)
            return (
                started_at is not None
                and started is not None
                and result is not None
                and started.get('request_id') == expected_request_id
                and result.get('request_id') == expected_request_id
                and started.get('trajectory_id') == trajectory_id
                and result.get('trajectory_id') == trajectory_id
                and started_received_at >= started_at
                and result_received_at >= started_received_at
                and self._relocalization_status_matches_pose(
                    started, expected_pose)
                and self._relocalization_status_matches_pose(
                    result, expected_pose)
            )

        result_matches = _evidence_matches(
            relocalization_started, relocalization, latest_trajectory)
        if not result_matches:
            timed_out = (
                started_at is not None
                and time.monotonic() - started_at >=
                STARTUP_RELOCALIZATION_PROBE_TIMEOUT_SEC
            )
            if not timed_out:
                return False
            with self._localization_generation_lock:
                if (
                    current_generation != self._localization_generation
                    or self._startup_relocalization_request_id !=
                    expected_request_id
                ):
                    return False
                with self._relocalization_condition:
                    relocalization_started = self._last_relocalization_started
                    relocalization = self._last_relocalization_status
                    latest_trajectory = (
                        self._latest_relocalization_trajectory_id)
                    result_matches = _evidence_matches(
                        relocalization_started,
                        relocalization,
                        latest_trajectory)
                    if not result_matches:
                        self._last_relocalization_started = None
                        self._last_relocalization_status = None
                        self._latest_relocalization_trajectory_id = -1
                if not result_matches:
                    self._startup_relocalization_started_monotonic = None
                    self._startup_relocalization_request_id = None
                    self._startup_relocalization_expected_pose = None
            if not result_matches:
                logger.warning(
                    "Startup relocalization probe request %d timed out after "
                    "%.1fs; retrying (%d/%d)",
                    expected_request_id,
                    STARTUP_RELOCALIZATION_PROBE_TIMEOUT_SEC,
                    self._startup_relocalization_probe_attempts,
                    STARTUP_RELOCALIZATION_PROBE_MAX_ATTEMPTS)
                self._start_startup_relocalization_probe(
                    current_generation, f"{context} timeout retry")
                return False

        corrected_pose_ok = self._scan_relocalization_status_ok(relocalization)
        dock_evidence_ok = self._startup_dock_seed_consensus_ok(
            relocalization)
        dock_candidate = (
            None if corrected_pose_ok or dock_evidence_ok else
            self._startup_dock_consensus_candidate())
        if dock_candidate is not None:
            if self._promote_startup_dock_candidate(
                    dock_candidate, current_generation, context):
                return False
        if not corrected_pose_ok and not dock_evidence_ok:
            if self._startup_relocalization_rejection_logged_id != expected_request_id:
                logger.warning(
                    "Startup relocalization probe request %d was rejected; "
                    "retrying automatically after %.1fs",
                    expected_request_id,
                    STARTUP_RELOCALIZATION_PROBE_RETRY_COOLDOWN_SEC)
                self._startup_relocalization_rejection_logged_id = (
                    expected_request_id)
            with self._localization_generation_lock:
                if (
                    current_generation == self._localization_generation
                    and self._startup_relocalization_request_id ==
                    expected_request_id
                ):
                    self._startup_relocalization_started_monotonic = None
                    self._startup_relocalization_request_id = None
                    self._startup_relocalization_expected_pose = None
                    self._startup_relocalization_retry_after_monotonic = (
                        time.monotonic() +
                        STARTUP_RELOCALIZATION_PROBE_RETRY_COOLDOWN_SEC)
                    with self._relocalization_condition:
                        self._last_relocalization_started = None
                        self._last_relocalization_status = None
                        self._latest_relocalization_trajectory_id = -1
            return False
        if dock_evidence_ok and not corrected_pose_ok:
            logger.info(
                "Startup localization keeps the calibrated dock seed despite "
                "a rejected correction: origin_score=%.3f dock_evidence=true",
                float(relocalization['origin_score']))

        stable_expected_pose = (
            self._matched_pose_from_status(relocalization)
            if corrected_pose_ok else expected_pose)
        if stable_expected_pose is None:
            stable_expected_pose = expected_pose
        stable_pose = self._wait_stable_startup_dock_pose(
            stable_expected_pose,
            f"startup recovery after {context}",
            STARTUP_RELOCALIZATION_PROBE_TIMEOUT_SEC,
            current_generation)
        if stable_pose is None:
            return False

        if not self._commit_navigation_localization_ready(
                current_generation,
                f"startup localization recovered after {context}"):
            return False
        logger.info(
            "Startup localization readiness recovered after %s; "
            "scan match and current TF/pose are healthy",
            context)
        return True

    def _enforce_pose_health_or_lock(self, context):
        executor_ok, executor_reason = self._executor_health()
        if not executor_ok:
            self._mark_pose_untrusted(executor_reason)
            logger.error(
                "Navigation request blocked because ROS executor failed: %s",
                executor_reason)
            return False
        if self._manual_relocalization_required:
            status = self._get_localization_status()
            ok, reason = self._check_pose_health()
            if (
                status.get('navigation_ready')
                and status.get('config') == NAVIGATION_LOCALIZATION_CONFIG
                and not status.get('switching')
                and ok
            ):
                self._set_manual_relocalization_required(
                    False, f"{context}: current localization is healthy")
                logger.warning(
                    "Cleared stale manual relocalization lock before %s",
                    context)
            else:
                logger.error(
                    "Navigation request blocked pending manual relocalization: "
                    "%s (%s)", context, reason)
                return False
        if self._localization_switching.is_set() or not self._navigation_localization_ready.is_set():
            if self._try_recover_startup_localization_ready(context):
                return True
            status = self._get_localization_status()
            logger.warning(
                "Navigation request blocked until localization config is ready: %s mode=%s config=%s",
                context, status.get('mode'), status.get('config'))
            return False
        ok, reason = self._check_pose_health()
        if ok:
            if not self._pose_trusted.is_set():
                self._mark_pose_trusted(
                    f"{context}: localization health recovered")
            return True
        msg = f"{context}: {reason}"
        self._mark_pose_untrusted(msg)
        logger.warning("Pose health check blocked navigation request: %s", msg)
        return False

    def _relocalization_diagnostic_snapshot(self):
        with self._relocalization_condition:
            status = (
                dict(self._last_relocalization_diagnostic)
                if self._last_relocalization_diagnostic else {})

        diagnostic = {}
        for key in ('request_id', 'trajectory_id', 'reason', 'source'):
            if key in status:
                diagnostic[key] = status[key]
        for key in ('accepted', 'matched'):
            value = status.get(key)
            diagnostic[key] = value if isinstance(value, bool) else None
        for key in (
                'score', 'origin_score',
                'correction_distance', 'correction_yaw'):
            try:
                value = float(status[key])
                diagnostic[key] = value if math.isfinite(value) else None
            except (KeyError, TypeError, ValueError):
                diagnostic[key] = None
        return diagnostic

    @staticmethod
    def _pose_health_error_code(reason):
        reason_lower = str(reason).lower()
        if 'unavailable' in reason_lower and 'tf ' in reason_lower:
            return 'tf_unavailable'
        if 'stale' in reason_lower and 'tf ' in reason_lower:
            return 'tf_stale'
        if 'non-finite' in reason_lower:
            return 'pose_invalid'
        if 'out of map bounds' in reason_lower:
            return 'pose_out_of_bounds'
        if 'pose jump' in reason_lower:
            return 'pose_jump'
        if 'pose health check exception' in reason_lower:
            return 'pose_invalid'
        return None

    def _localization_failure_payload(self, context):
        localization = self._get_localization_status()
        relocalization = self._relocalization_diagnostic_snapshot()
        with self._localization_generation_lock:
            failure_reason = self._last_localization_failure_reason
            restore_done = self._pose_restore_done.is_set()
            request_id = self._startup_relocalization_request_id

        relocalization_reason = str(
            relocalization.get('reason') or '').lower()
        relocalization_source = str(
            relocalization.get('source') or '')
        is_manual_relocalization = (
            relocalization_source == 'manual_initial_pose')
        executor_ok, executor_reason = self._executor_health()
        if not executor_ok:
            error_code = 'ros_executor_failed'
            message = 'The ROS executor is unavailable.'
            reason = executor_reason
        elif self._manual_relocalization_required:
            error_code = 'manual_relocalization_required'
            message = 'Localization requires a new initial pose.'
            reason = failure_reason or 'manual relocalization is required'
        elif localization.get('switching'):
            error_code = 'localization_switching'
            message = 'The localization process is switching configuration.'
            reason = failure_reason or 'localization configuration is switching'
        elif localization.get('mode') in ('mapping', 'update_mapping'):
            error_code = 'mapping_active'
            message = 'Navigation is unavailable while map creation is active.'
            reason = (
                failure_reason
                or f"localization mode is {localization.get('mode')}")
        elif localization.get('mode') == 'map_saving':
            error_code = 'map_reload_required'
            message = (
                'The saved map must be loaded and relocalized before '
                'navigation.')
            reason = failure_reason or 'map save finished the active trajectory'
        elif localization.get('mode') == 'manual_initial_pose_pending':
            error_code = 'relocalization_pending'
            message = 'The selected initial pose is being validated.'
            reason = failure_reason or 'manual initial pose validation is pending'
        elif request_id is not None:
            error_code = 'relocalization_pending'
            message = 'Cartographer scan validation is still in progress.'
            reason = 'waiting for Cartographer relocalization result'
        elif (
                relocalization_reason == 'no_match'
                or relocalization.get('matched') is False
        ):
            error_code = 'relocalization_no_match'
            message = (
                'Cartographer could not match the selected initial pose to '
                'the current laser scan.'
                if is_manual_relocalization else
                'Cartographer could not match the fixed dock pose to the '
                'current laser scan.')
            reason = relocalization.get('reason') or 'no_match'
        elif (
                relocalization_reason == 'safety_gate'
                or (
                    relocalization.get('matched') is True
                    and relocalization.get('accepted') is False
                )
        ):
            error_code = 'relocalization_safety_gate'
            message = (
                'Cartographer found a match for the selected initial pose, '
                'but it exceeded the manual correction limits '
                f'({self.manual_relocalization_max_correction_distance:.2f} m / '
                f'{self.manual_relocalization_max_correction_yaw:.2f} rad).'
                if is_manual_relocalization else
                'Cartographer found a nearby dock candidate; startup is '
                'collecting repeated scan matches before accepting the shifted '
                'dock pose.')
            reason = relocalization.get('reason') or 'safety_gate'
        elif not restore_done:
            error_code = 'startup_localization_pending'
            message = 'Fixed-dock startup localization has not completed.'
            reason = failure_reason or 'fixed dock startup localization is pending'
        elif failure_reason and (
                'startup' in failure_reason.lower()
                or 'navigation localization switch' in failure_reason.lower()
        ):
            error_code = 'startup_localization_pending'
            message = 'Fixed-dock startup localization has not completed.'
            reason = failure_reason
        else:
            pose_ok, pose_reason = self._check_pose_health()
            pose_code = (
                None if pose_ok
                else self._pose_health_error_code(pose_reason))
            if pose_code:
                error_code = pose_code
                message = {
                    'tf_unavailable': 'Localization transform is unavailable.',
                    'tf_stale': 'Localization transform is stale.',
                    'pose_invalid': 'The current localization pose is invalid.',
                    'pose_out_of_bounds': 'The current pose is outside the active map.',
                    'pose_jump': 'The localization pose changed implausibly.',
                }[pose_code]
                reason = pose_reason
            else:
                error_code = 'localization_not_ready'
                message = 'Robot localization is not ready for navigation.'
                reason = (
                    failure_reason or pose_reason
                    or 'localization readiness has not been established')

        return {
            'accepted': False,
            'retryable': True,
            # Compatibility for existing clients.
            'error': 'Robot localization is not ready',
            'error_code': error_code,
            'message': message,
            'reason': str(reason),
            'context': context,
            'localization': localization,
            'relocalization': relocalization,
        }

    def _localization_required_navigation_error(self, context):
        if self._enforce_pose_health_or_lock(context):
            healthy, reason = self._nav2_pipeline_health()
            if not healthy:
                return jsonify({
                    'status': 'error', 'accepted': False, 'retryable': True,
                    'error_code': 'NAV2_DATA_UNAVAILABLE', 'error': reason}), 503
            return None
        payload = self._localization_failure_payload(context)
        return jsonify(payload), (503 if payload['error_code'] == 'ros_executor_failed' else 409)

    def _get_localization_client_status(self):
        status = self._get_localization_status()
        if status.get('navigation_ready'):
            return status
        failure = self._localization_failure_payload('navigation state')
        status.update({
            'error_code': failure['error_code'],
            'message': failure['message'],
            'reason': failure['reason'],
            'relocalization': failure['relocalization'],
        })
        return status

    @staticmethod
    def _relocalization_status_matches_pose(status, expected_pose):
        try:
            requested = status['requested_pose']
            dx = float(requested['x']) - float(expected_pose[0])
            dy = float(requested['y']) - float(expected_pose[1])
            yaw = abs(NavigationServer._normalize_angle(
                float(requested['yaw']) - float(expected_pose[2])))
        except (KeyError, TypeError, ValueError):
            return False
        return math.hypot(dx, dy) <= 0.03 and yaw <= 0.03

    def _wait_for_relocalization_start(
            self, expected_pose, request_id, started_at, timeout_sec,
            localization_generation):
        deadline = time.monotonic() + max(0.1, float(timeout_sec))
        while True:
            if (
                    localization_generation !=
                    self._current_localization_generation()
            ):
                return None
            with self._relocalization_condition:
                status = self._last_relocalization_started
                if (
                    status is not None and
                    status.get('request_id') == request_id and
                    status.get('_received_monotonic', 0.0) >= started_at and
                    self._relocalization_status_matches_pose(
                        status, expected_pose)
                ):
                    return status
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return None
                self._relocalization_condition.wait(timeout=min(0.25, remaining))

    def _wait_for_relocalization_status(
            self, trajectory_id, expected_pose, request_id,
            started_at, timeout_sec, localization_generation):
        deadline = time.monotonic() + max(0.1, float(timeout_sec))
        while True:
            if (
                    localization_generation !=
                    self._current_localization_generation()
            ):
                return None
            with self._relocalization_condition:
                status = self._last_relocalization_status
                if (
                    status is not None and
                    status.get('trajectory_id') == trajectory_id and
                    status.get('request_id') == request_id and
                    status.get('_received_monotonic', 0.0) >= started_at and
                    self._relocalization_status_matches_pose(
                        status, expected_pose)
                ):
                    return status
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return None
                self._relocalization_condition.wait(timeout=min(0.25, remaining))

    def _publish_initial_pose_and_wait_status(
            self, pose, timeout_sec, localization_generation=None):
        if localization_generation is None:
            localization_generation = self._current_localization_generation()
        pose = (
            float(pose[0]),
            float(pose[1]),
            self._normalize_angle(float(pose[2])),
        )
        with self._localization_generation_lock:
            if localization_generation != self._localization_generation:
                return None, None
            with self._relocalization_condition:
                self._last_relocalization_started = None
                self._last_relocalization_status = None
            started_at = time.monotonic()
            deadline = started_at + max(0.1, float(timeout_sec))
            request_id = self.navigator.setInitialPoseByPoint(*pose)
            request_contexts = getattr(
                self, '_relocalization_request_context', None)
            if request_contexts is None:
                request_contexts = {}
                self._relocalization_request_context = request_contexts
            request_contexts[request_id] = {
                'generation': localization_generation,
                'source': getattr(
                    self, '_localization_source', 'unknown'),
            }
            while len(request_contexts) > 32:
                request_contexts.pop(next(iter(request_contexts)))
        self._last_pose_health_sample = None
        started = self._wait_for_relocalization_start(
            pose, request_id, started_at, deadline - time.monotonic(),
            localization_generation)
        if started is None:
            return None, None
        trajectory_id = started['trajectory_id']
        status = self._wait_for_relocalization_status(
            trajectory_id, pose, request_id,
            started_at, deadline - time.monotonic(),
            localization_generation)
        return status, trajectory_id

    @staticmethod
    def _matched_pose_from_status(status):
        try:
            matched = status['matched_pose']
            return (
                float(matched['x']),
                float(matched['y']),
                NavigationServer._normalize_angle(float(matched['yaw'])),
            )
        except (KeyError, TypeError, ValueError):
            return None

    def _wait_stable_relocalized_pose(
            self, expected_pose, context, timeout_sec, abort_on_cancel=True,
            localization_generation=None):
        if localization_generation is None:
            localization_generation = self._current_localization_generation()
        deadline = time.monotonic() + max(0.5, float(timeout_sec))
        stable_since = None
        last_reason = "unknown"
        while time.monotonic() < deadline:
            if (
                    localization_generation !=
                    self._current_localization_generation()
            ):
                logger.info(
                    "%s stability wait cancelled by a newer localization "
                    "generation",
                    context)
                return None
            if abort_on_cancel and self._get_state() == RobotState.CANCELLING:
                return None
            ok, last_reason = self._check_pose_health()
            try:
                pose = self.navigator.getCurrentPose()
                distance = self._distance_xy(
                    pose[0], pose[1], expected_pose[0], expected_pose[1])
                yaw = abs(self._normalize_angle(pose[2] - expected_pose[2]))
            except Exception as error:
                last_reason = f"pose read failed: {error}"
                time.sleep(0.1)
                continue
            if ok and distance <= 0.20 and yaw <= 0.20:
                now = time.monotonic()
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= self.post_goal_self_localization_stable_sec:
                    return tuple(float(value) for value in pose)
            else:
                stable_since = None
            time.sleep(0.1)
        logger.warning(
            "%s did not reach a stable validated pose: %s", context, last_reason)
        return None

    def _scan_relocalization_status_ok(self, status):
        return _scan_validated_relocalization_status_ok(
            status,
            self.post_goal_self_localization_min_score,
            self.post_goal_self_localization_nontrivial_min_score,
            self.post_goal_self_localization_max_correction_distance,
            self.post_goal_self_localization_max_correction_yaw,
            self.post_goal_self_localization_min_score_improvement,
            self.post_goal_self_localization_negligible_distance,
            self.post_goal_self_localization_negligible_yaw)

    def _manual_relocalization_candidate_ok(self, status):
        """Accept a coarse manual candidate for a strict second-pass check.

        The operator click is only a search center.  A candidate may be rejected
        by Cartographer's one-shot safety gate and still be useful when it
        clearly improves scan alignment and remains inside the bounded local
        search window.  The candidate is never committed here; it must pass an
        independent strict re-seed below.
        """
        try:
            score = float(status['score'])
        except (KeyError, TypeError, ValueError):
            return False
        if not (math.isfinite(score) and score >= self.manual_relocalization_min_candidate_score):
            return False
        if status.get('matched') is not True:
            return False
        if status.get('accepted') is True:
            return self._manual_relocalization_within_tolerance(status)
        if status.get('reason') != 'safety_gate':
            return False
        # For a manual map click, the first pass is intentionally coarse.
        # Do not require score improvement relative to the clicked seed: in
        # repetitive corridors origin_score may already be high.  Safety comes
        # from the independent strict re-seed, not from a cliff threshold here.
        return self._manual_relocalization_within_tolerance(status)

    def _manual_relocalization_within_tolerance(self, status):
        try:
            correction_distance = float(status['correction_distance'])
            correction_yaw = float(status['correction_yaw'])
        except (KeyError, TypeError, ValueError):
            return False
        return (
            math.isfinite(correction_distance)
            and math.isfinite(correction_yaw)
            and 0.0 <= correction_distance <=
            self.manual_relocalization_max_correction_distance
            and 0.0 <= correction_yaw <=
            self.manual_relocalization_max_correction_yaw
        )

    def _manual_relocalization_pose_within_tolerance(
            self, matched_pose, requested_pose):
        if matched_pose is None or requested_pose is None:
            return False
        try:
            correction_distance = self._distance_xy(
                matched_pose[0], matched_pose[1],
                requested_pose[0], requested_pose[1])
            correction_yaw = abs(self._normalize_angle(
                matched_pose[2] - requested_pose[2]))
        except (IndexError, TypeError, ValueError):
            return False
        return (
            math.isfinite(correction_distance)
            and math.isfinite(correction_yaw)
            and correction_distance <=
            self.manual_relocalization_max_correction_distance
            and correction_yaw <= self.manual_relocalization_max_correction_yaw
        )

    def _manual_relocalization_recheck_ok(self, status, requested_pose):
        """Strictly confirm a coarse candidate on an independent re-seed."""
        if status.get('matched') is not True:
            return False
        if status.get('accepted') is False and status.get('reason') != 'safety_gate':
            return False
        try:
            score = float(status['score'])
            local_correction_distance = float(status['correction_distance'])
            local_correction_yaw = float(status['correction_yaw'])
            matched_pose = self._matched_pose_from_status(status)
        except (KeyError, TypeError, ValueError):
            return False
        return (
            matched_pose is not None
            and all(math.isfinite(value) for value in (
                score, local_correction_distance, local_correction_yaw))
            and score >= self.manual_relocalization_strict_score
            and 0.0 <= local_correction_distance <=
            self.post_goal_self_localization_negligible_distance
            and 0.0 <= local_correction_yaw <=
            self.post_goal_self_localization_negligible_yaw
            and self._manual_relocalization_pose_within_tolerance(
                matched_pose, requested_pose)
        )

    def _record_startup_dock_evidence(self, status):
        """Record one fixed-dock scan result for temporal consensus.

        The configured dock pose is a strong search prior, not an immutable
        map truth.  The physical dock may have moved slightly or tag_0 may be
        imprecise, so rejected safety-gate matches are retained as evidence.
        """
        if not status:
            return None
        try:
            origin_score = float(status.get('origin_score'))
            match_score = float(status.get('score'))
            correction_distance = float(status.get('correction_distance', 0.0))
            correction_yaw = float(status.get('correction_yaw', 0.0))
        except (TypeError, ValueError):
            return None
        if not all(math.isfinite(value) for value in (
                origin_score, match_score, correction_distance,
                correction_yaw)):
            return None
        matched_pose = self._matched_pose_from_status(status)
        sample = {
            'origin_score': origin_score,
            'score': match_score,
            'matched': status.get('matched') is True,
            'accepted': status.get('accepted') is True,
            'reason': str(status.get('reason', '')),
            'correction_distance': correction_distance,
            'correction_yaw': correction_yaw,
            'matched_pose': matched_pose,
            'received': time.monotonic(),
        }
        lock = getattr(self, '_startup_dock_evidence_lock', None)
        if lock is None:
            self._startup_dock_evidence = list(
                getattr(self, '_startup_dock_evidence', []))
            self._startup_dock_evidence.append(sample)
            keep = max(STARTUP_DOCK_CONSENSUS_SAMPLES * 3, 9)
            self._startup_dock_evidence = self._startup_dock_evidence[-keep:]
        else:
            with lock:
                self._startup_dock_evidence.append(sample)
                keep = max(STARTUP_DOCK_CONSENSUS_SAMPLES * 3, 9)
                self._startup_dock_evidence = self._startup_dock_evidence[-keep:]
        return sample

    def _startup_dock_seed_consensus_ok(self, status):
        """Return True only when the configured dock seed itself is plausible.

        A high score alone is not enough: if the matcher repeatedly proposes a
        20-30 cm shift, that is evidence that the physical dock/tag_0 location
        moved slightly.  Such evidence is handled by candidate consensus below
        instead of locking navigation to the stale configured seed.
        """
        sample = self._record_startup_dock_evidence(status)
        if sample is None:
            return False
        correction_is_small = (
            0.0 <= sample['correction_distance'] <= STARTUP_DOCK_POSE_TOLERANCE_M
            and 0.0 <= sample['correction_yaw'] <= STARTUP_DOCK_YAW_TOLERANCE_RAD
        )
        if (
            correction_is_small
            and sample['origin_score'] >= STARTUP_DOCK_STRICT_ORIGIN_SCORE
            and sample['matched']
            and sample['score'] >= STARTUP_DOCK_MIN_MATCH_SCORE
        ):
            return True

        lock = getattr(self, '_startup_dock_evidence_lock', None)
        if lock is None:
            samples = list(getattr(self, '_startup_dock_evidence', []))
        else:
            with lock:
                samples = list(self._startup_dock_evidence)
        samples = samples[-STARTUP_DOCK_CONSENSUS_SAMPLES:]
        if len(samples) < STARTUP_DOCK_CONSENSUS_SAMPLES:
            return False
        # Temporal agreement may validate the configured seed only when every
        # recent matcher correction remains inside the seed tolerance.
        if not all(
            item['matched']
            and item['correction_distance'] <= STARTUP_DOCK_POSE_TOLERANCE_M
            and item['correction_yaw'] <= STARTUP_DOCK_YAW_TOLERANCE_RAD
            for item in samples
        ):
            return False
        origins = [item['origin_score'] for item in samples]
        matches = [item['score'] for item in samples]
        origin_median = sorted(origins)[len(origins) // 2]
        score_median = sorted(matches)[len(matches) // 2]
        spread = max(origins) - min(origins)
        return (
            min(origins) >= STARTUP_DOCK_RELAXED_ORIGIN_SCORE
            and origin_median >= STARTUP_DOCK_RELAXED_ORIGIN_SCORE
            and score_median >= STARTUP_DOCK_MIN_MATCH_SCORE
            and spread <= STARTUP_DOCK_MAX_SCORE_SPREAD
        )

    def _startup_implicit_relocalization_result_ok(self, status):
        """Accept only a safe automatic Cartographer startup result.

        request_id=0 is emitted by Cartographer's own startup trajectory rather
        than by an explicit /initialpose request.  It is valid only during the
        fixed-dock startup phase, must already be accepted by Cartographer, and
        must remain inside the small dock-local search region around the
        configured seed.  This prevents delayed/stale request_id=0 results from
        unlocking navigation later in a run.
        """
        if not isinstance(status, dict):
            return False
        if int(status.get('request_id', -1)) != 0:
            return False
        active_request = getattr(
            self, '_startup_relocalization_request_id', None)
        if active_request not in (None, -1):
            # Once an explicit fixed-dock probe is in flight, request_id=0 is
            # no longer startup evidence; it can only be a delayed result from
            # an earlier Cartographer trajectory.
            return False
        if status.get('accepted') is not True or status.get('matched') is not True:
            return False
        try:
            score = float(status.get('score', 0.0))
            correction_distance = float(
                status.get('correction_distance', float('inf')))
            correction_yaw = float(
                status.get('correction_yaw', float('inf')))
        except (TypeError, ValueError):
            return False
        if (
            score < STARTUP_DOCK_CANDIDATE_MIN_SCORE
            or correction_distance > STARTUP_DOCK_CANDIDATE_MAX_CORRECTION_DISTANCE
            or correction_yaw > STARTUP_DOCK_CANDIDATE_MAX_CORRECTION_YAW
        ):
            return False
        localization_status = self._get_localization_status()
        if (
            localization_status.get('navigation_ready')
            or localization_status.get('mode') not in (
                'navigation_local_initializing',
                'dock_startup_navigation_local',
                'startup_global')
            or localization_status.get('config') != NAVIGATION_LOCALIZATION_CONFIG
        ):
            return False
        seed = getattr(self, '_startup_relocalization_seed_pose', None)
        matched_pose = self._matched_pose_from_status(status)
        if seed is None or matched_pose is None:
            return False
        shift = self._distance_xy(
            matched_pose[0], matched_pose[1], seed[0], seed[1])
        yaw_shift = abs(self._normalize_angle(matched_pose[2] - seed[2]))
        return (
            shift <= STARTUP_DOCK_CANDIDATE_MAX_CORRECTION_DISTANCE
            and yaw_shift <= STARTUP_DOCK_CANDIDATE_MAX_CORRECTION_YAW
        )

    def _startup_dock_consensus_candidate(self):
        """Return a repeatable nearby matched pose, or None.

        This is intentionally local: startup is guaranteed to occur on the
        charging dock, and the dock is expected to be fixed.  We therefore
        accept only a small, repeatable correction around the configured seed
        instead of doing whole-map global localization.
        """
        lock = getattr(self, '_startup_dock_evidence_lock', None)
        if lock is None:
            samples = list(getattr(self, '_startup_dock_evidence', []))
        else:
            with lock:
                samples = list(self._startup_dock_evidence)
        samples = samples[-STARTUP_DOCK_CONSENSUS_SAMPLES:]
        if len(samples) < STARTUP_DOCK_CONSENSUS_SAMPLES:
            return None
        for item in samples:
            if (
                not item.get('matched')
                or item.get('matched_pose') is None
                or float(item.get('score', 0.0)) < STARTUP_DOCK_CANDIDATE_MIN_SCORE
                or (
                    float(item.get('score', 0.0))
                    - float(item.get('origin_score', 0.0))
                ) < STARTUP_DOCK_CANDIDATE_MIN_SCORE_IMPROVEMENT
                or float(item.get('correction_distance', float('inf'))) >
                STARTUP_DOCK_CANDIDATE_MAX_CORRECTION_DISTANCE
                or float(item.get('correction_yaw', float('inf'))) >
                STARTUP_DOCK_CANDIDATE_MAX_CORRECTION_YAW
            ):
                return None

        poses = [tuple(item['matched_pose']) for item in samples]
        xs = sorted(pose[0] for pose in poses)
        ys = sorted(pose[1] for pose in poses)
        x = xs[len(xs) // 2]
        y = ys[len(ys) // 2]
        sin_sum = sum(math.sin(pose[2]) for pose in poses)
        cos_sum = sum(math.cos(pose[2]) for pose in poses)
        yaw = math.atan2(sin_sum, cos_sum)
        position_spread = max(
            self._distance_xy(pose[0], pose[1], x, y) for pose in poses)
        yaw_spread = max(
            abs(self._normalize_angle(pose[2] - yaw)) for pose in poses)
        if (
            position_spread > STARTUP_DOCK_CANDIDATE_MAX_POSITION_SPREAD
            or yaw_spread > STARTUP_DOCK_CANDIDATE_MAX_YAW_SPREAD
        ):
            return None
        logger.info(
            'Fixed-dock candidate consensus: pose=(%.3f, %.3f, %.3f) '
            'spread=(%.3fm, %.3frad) samples=%d',
            x, y, yaw, position_spread, yaw_spread, len(samples))
        return (float(x), float(y), float(yaw))

    def _promote_startup_dock_candidate(self, candidate_pose, generation, context):
        """Re-seed Cartographer once from a repeatable nearby dock candidate."""
        if candidate_pose is None:
            return False
        candidate_pose = (
            float(candidate_pose[0]), float(candidate_pose[1]),
            self._normalize_angle(float(candidate_pose[2])))
        with self._localization_generation_lock:
            if generation != self._localization_generation:
                return False
            current_seed = self._startup_relocalization_seed_pose
            if current_seed is None:
                return False
            shift = self._distance_xy(
                candidate_pose[0], candidate_pose[1],
                current_seed[0], current_seed[1])
            yaw_shift = abs(self._normalize_angle(
                candidate_pose[2] - current_seed[2]))
            if (
                shift > STARTUP_DOCK_CANDIDATE_MAX_CORRECTION_DISTANCE
                or yaw_shift > STARTUP_DOCK_CANDIDATE_MAX_CORRECTION_YAW
                or self._startup_dock_candidate_promotions >=
                STARTUP_DOCK_MAX_CANDIDATE_PROMOTIONS
            ):
                logger.warning(
                    'Fixed-dock candidate promotion rejected: shift=%.3fm '
                    'yaw=%.3frad promotions=%d/%d',
                    shift, yaw_shift, self._startup_dock_candidate_promotions,
                    STARTUP_DOCK_MAX_CANDIDATE_PROMOTIONS)
                return False
            old_seed = current_seed
            self._startup_dock_candidate_promotions += 1
            self._startup_relocalization_seed_pose = candidate_pose
            self._startup_relocalization_started_monotonic = None
            self._startup_relocalization_request_id = None
            self._startup_relocalization_expected_pose = None
            self._startup_relocalization_retry_after_monotonic = 0.0
            # Confirmation from the promoted pose is a new validation phase;
            # do not inherit the old seed's probe budget/cooldown.
            self._startup_relocalization_probe_attempts = 0
            self._startup_relocalization_probe_exhausted_logged = False
            self._startup_relocalization_rejection_logged_id = None
            self._set_localization_mode(
                'navigation_local_initializing',
                NAVIGATION_LOCALIZATION_CONFIG,
                generation)
            with self._relocalization_condition:
                self._last_relocalization_started = None
                self._last_relocalization_status = None
                self._latest_relocalization_trajectory_id = -1
            lock = getattr(self, '_startup_dock_evidence_lock', None)
            if lock is None:
                self._startup_dock_evidence = []
            else:
                with lock:
                    self._startup_dock_evidence = []
        logger.warning(
            'Fixed-dock seed promoted after temporal consensus: '
            'old=(%.3f, %.3f, %.3f) new=(%.3f, %.3f, %.3f) '
            'shift=%.3fm yaw=%.3frad context=%s',
            old_seed[0], old_seed[1], old_seed[2],
            candidate_pose[0], candidate_pose[1], candidate_pose[2],
            shift, yaw_shift, context)
        return self._start_startup_relocalization_probe(
            generation, f'{context}: promoted dock candidate')

    def _startup_dock_stationary(self):
        lock = getattr(self, '_odom_lock', None)
        if lock is None:
            return True
        with lock:
            msg = self._latest_odom
            received_at = self._latest_odom_time
        if msg is None or received_at <= 0.0:
            return False
        if time.monotonic() - received_at > 1.0:
            return False
        linear = abs(float(msg.twist.twist.linear.x))
        angular = abs(float(msg.twist.twist.angular.z))
        return (
            linear <= STARTUP_DOCK_MAX_LINEAR_SPEED_MPS
            and angular <= STARTUP_DOCK_MAX_ANGULAR_SPEED_RPS
        )

    def _wait_stable_startup_dock_pose(
            self, expected_pose, context, timeout_sec, localization_generation):
        deadline = time.monotonic() + max(1.0, float(timeout_sec))
        stable_since = None
        last_reason = 'waiting for fixed dock pose'
        charge_seen = False
        while time.monotonic() < deadline:
            if localization_generation != self._current_localization_generation():
                return None
            ok, last_reason = self._check_pose_health()
            try:
                charge_seen = charge_seen or self._is_charge_signal_active(
                    STARTUP_DOCK_CHARGE_SIGNAL_MAX_AGE_SEC)
            except Exception:
                pass
            try:
                pose = self.navigator.getCurrentPose()
                distance = self._distance_xy(
                    pose[0], pose[1], expected_pose[0], expected_pose[1])
                yaw = abs(self._normalize_angle(pose[2] - expected_pose[2]))
            except Exception as error:
                last_reason = f'dock pose read failed: {error}'
                time.sleep(0.1)
                continue
            stationary = self._startup_dock_stationary()
            if (
                ok
                and stationary
                and distance <= STARTUP_DOCK_POSE_TOLERANCE_M
                and yaw <= STARTUP_DOCK_YAW_TOLERANCE_RAD
            ):
                now = time.monotonic()
                if stable_since is None:
                    stable_since = now
                if now - stable_since >= STARTUP_DOCK_STABLE_SEC:
                    logger.info(
                        'Fixed-dock startup pose stable: dist=%.3fm yaw=%.3frad '
                        'stationary=true charge_seen=%s hold=%.1fs',
                        distance, yaw, charge_seen, STARTUP_DOCK_STABLE_SEC)
                    return tuple(float(value) for value in pose)
            else:
                stable_since = None
                last_reason = (
                    f'dock seed stability dist={distance:.3f} yaw={yaw:.3f} '
                    f'stationary={stationary} pose_health={ok}')
            time.sleep(0.1)
        logger.warning('%s did not verify fixed dock pose: %s', context, last_reason)
        return None

    def _scan_relocalization_seed_pose_ok(self, status):
        """Validate a map-bound saved or user-selected pose at its origin."""
        try:
            origin_score = float(status['origin_score'])
        except (KeyError, TypeError, ValueError):
            return False
        return (
            math.isfinite(origin_score)
            and origin_score >= self.seeded_relocalization_min_origin_score
        )

    def _relocalization_transaction_is_current(
            self, generation, trajectory_id):
        if generation != self._current_localization_generation():
            return False
        with self._relocalization_condition:
            return self._latest_relocalization_trajectory_id == trajectory_id

    def _rollback_post_goal_relocalization(
            self, previous_pose, context, generation, superseded_trajectory_id):
        if not self._relocalization_transaction_is_current(
                generation, superseded_trajectory_id):
            logger.warning(
                "%s rollback aborted: a newer relocalization request owns the pose",
                context)
            return False
        logger.warning(
            "%s: rolling back to pre-anchor pose (%.3f, %.3f, %.3f)",
            context, *previous_pose)
        trajectory_id = None

        def _fail_current_rollback(reason, message):
            with self._localization_generation_lock:
                if generation != self._localization_generation:
                    return False
                if trajectory_id is not None:
                    with self._relocalization_condition:
                        if self._latest_relocalization_trajectory_id != trajectory_id:
                            return False
                self._mark_pose_untrusted(reason)
                self._set_manual_relocalization_required(False, reason)
            logger.error(message)
            return False

        try:
            status, trajectory_id = self._publish_initial_pose_and_wait_status(
                previous_pose, self.post_goal_self_localization_timeout,
                generation)
            if status is None or trajectory_id is None:
                reason = f"{context}: relocalization rollback was not scan validated"
                return _fail_current_rollback(
                    reason,
                    f"{context} rollback rejected: no scan match result")
            if not self._relocalization_transaction_is_current(
                    generation, trajectory_id):
                logger.warning(
                    "%s rollback result ignored: newer relocalization detected",
                    context)
                return False
            if not self._scan_relocalization_status_ok(status):
                reason = f"{context}: relocalization rollback was not scan validated"
                return _fail_current_rollback(
                    reason,
                    f"{context} rollback rejected: scan match not accepted")
            expected_pose = self._matched_pose_from_status(status)
            if expected_pose is None:
                reason = f"{context}: relocalization rollback pose malformed"
                return _fail_current_rollback(
                    reason, f"{context} rollback pose malformed")
            restored_pose = self._wait_stable_relocalized_pose(
                expected_pose,
                f"{context} rollback",
                self.post_goal_self_localization_timeout,
                abort_on_cancel=False,
                localization_generation=generation)
            if restored_pose is None:
                reason = f"{context}: relocalization rollback failed"
                return _fail_current_rollback(
                    reason, f"{context} rollback did not stabilize")
            if not self._relocalization_transaction_is_current(
                    generation, trajectory_id):
                logger.warning(
                    "%s rollback completion ignored: newer relocalization detected",
                    context)
                return False
            with self._localization_generation_lock:
                if generation != self._localization_generation:
                    return False
                with self._relocalization_condition:
                    if self._latest_relocalization_trajectory_id != trajectory_id:
                        return False
                self._set_manual_relocalization_required(
                    False, f"{context}: scan-validated rollback complete")
                self._mark_pose_trusted(
                    f"{context}: relocalization rollback complete")
            return True
        except Exception as error:
            reason = f"{context}: relocalization rollback exception"
            return _fail_current_rollback(
                reason, f"{context} rollback failed: {error}")

    def _apply_scan_validated_post_goal_pose(self, target_pose, context):
        logger.info(
            "%s skipped: post-goal Cartographer trajectory re-seeding is "
            "disabled", context)
        return None

    def _apply_scan_validated_post_goal_pose_locked(
            self, target_pose, context, generation):
        if not self._wait_initialpose_subscriber(
                timeout_sec=1.0,
                localization_generation=generation):
            logger.warning("%s skipped: initialpose subscriber unavailable", context)
            return None
        if not self._wait_relocalization_status_publisher(timeout_sec=1.0):
            logger.warning(
                "%s skipped safely: Cartographer validation publisher unavailable",
                context)
            return None

        try:
            previous_pose = tuple(
                float(value) for value in self.navigator.getCurrentPose())
        except Exception as error:
            logger.warning("%s skipped: failed to read current pose: %s", context, error)
            return None

        logger.info(
            "%s starts: requested=(%.3f, %.3f, %.3f) previous=(%.3f, %.3f, %.3f)",
            context, *target_pose, *previous_pose)
        with self._relocalization_condition:
            baseline_trajectory_id = self._latest_relocalization_trajectory_id
        status, trajectory_id = self._publish_initial_pose_and_wait_status(
            target_pose, self.post_goal_self_localization_timeout,
            generation)
        if status is None:
            logger.warning(
                "%s rejected: no Cartographer validation result within %.1fs",
                context, self.post_goal_self_localization_timeout)
            self._rollback_post_goal_relocalization(
                previous_pose,
                context,
                generation,
                trajectory_id if trajectory_id is not None
                else baseline_trajectory_id)
            return None

        if not self._scan_relocalization_status_ok(status):
            logger.warning(
                "%s rejected by scan gate: accepted=%s score=%s "
                "correction=(%sm, %srad) reason=%s",
                context,
                status.get('accepted'),
                status.get('score'),
                status.get('correction_distance'),
                status.get('correction_yaw'),
                status.get('reason', 'unknown'))
            self._rollback_post_goal_relocalization(
                previous_pose, context, generation, trajectory_id)
            return None

        if not self._relocalization_transaction_is_current(
                generation, trajectory_id):
            logger.warning(
                "%s result ignored: a newer relocalization request owns the pose",
                context)
            return False

        matched_pose = self._matched_pose_from_status(status)
        if matched_pose is None:
            logger.warning("%s rejected: matched pose is malformed", context)
            self._rollback_post_goal_relocalization(
                previous_pose, context, generation, trajectory_id)
            return None
        stable_pose = self._wait_stable_relocalized_pose(
            matched_pose, context, self.post_goal_self_localization_timeout,
            localization_generation=generation)
        if stable_pose is None:
            self._rollback_post_goal_relocalization(
                previous_pose, context, generation, trajectory_id)
            return None
        if not self._relocalization_transaction_is_current(
                generation, trajectory_id):
            logger.warning(
                "%s completion ignored: newer relocalization detected", context)
            return False

        self._set_manual_relocalization_required(
            False, f"{context}: scan-validated anchor applied")
        self._mark_pose_trusted(f"{context}: scan-validated anchor applied")
        logger.info(
            "%s applied: score=%.3f correction=(%.3fm, %.3frad) "
            "pose=(%.3f, %.3f, %.3f)",
            context,
            float(status['score']),
            float(status['correction_distance']),
            float(status['correction_yaw']),
            *stable_pose)
        return True

    def _post_goal_self_localize_after_single_goal(
            self, target_x, target_y, target_theta, tag=None):
        """Re-seed Cartographer at a verified single-goal pose."""
        if not self.post_goal_self_localization_enabled:
            logger.info("Single goal self-localization skipped: disabled")
            return True

        tag_label = tag or "single_goal"
        target_x = float(target_x)
        target_y = float(target_y)
        target_theta = self._normalize_angle(float(target_theta))
        try:
            x_now, y_now, theta_now = self.navigator.getCurrentPose()
            dist = self._distance_xy(x_now, y_now, target_x, target_y)
            yaw = abs(self._normalize_angle(target_theta - theta_now))
            accept_distance = getattr(
                self, "single_final_accept_distance", self.single_final_refine_distance)
            if (
                dist > accept_distance or
                yaw > self.single_final_yaw_tolerance
            ):
                logger.warning(
                    "Single goal self-localization skipped before initialpose publish: "
                    "current=(%.3f, %.3f, %.3f) target=(%.3f, %.3f, %.3f) "
                    "error=(%.3f m, %.3f rad) tol=(%.3f m, %.3f rad)",
                    x_now,
                    y_now,
                    theta_now,
                    target_x,
                    target_y,
                    target_theta,
                    dist,
                    yaw,
                    accept_distance,
                    self.single_final_yaw_tolerance)
                return False
        except Exception as e:
            logger.warning("Single goal self-localization skipped: failed to read current pose: %s", e)
            return False

        result = self._apply_scan_validated_post_goal_pose(
            (target_x, target_y, target_theta),
            f"single goal {tag_label} self-localization")
        return result

    def _post_goal_self_localize_after_queue_segment(
            self, idx, total, target_x, target_y, target_theta, tag=None):
        """Re-seed Cartographer at a verified queue segment target pose."""
        if not self.post_goal_self_localization_enabled:
            logger.info(
                "Queue segment %d/%d self-localization skipped: disabled",
                idx, total)
            return True
        if not self.queue_segment_anchor_enabled:
            logger.info(
                "Queue segment %d/%d self-localization skipped: queue anchor disabled",
                idx, total)
            return True

        tag_label = tag or f"segment_{idx}"
        verify_result = self.task_manager._verify_queue_segment_arrival(
            idx, total, target_x, target_y, target_theta, tag=tag)
        if verify_result != TaskResult.SUCCEEDED:
            logger.warning(
                "Queue segment %d/%d %s self-localization skipped: arrival verify failed",
                idx, total, tag_label)
            return False

        target_x = float(target_x)
        target_y = float(target_y)
        target_theta = self._normalize_angle(float(target_theta))
        result = self._apply_scan_validated_post_goal_pose(
            (target_x, target_y, target_theta),
            f"queue segment {idx}/{total} {tag_label} self-localization")
        if self._get_state() == RobotState.CANCELLING:
            return False
        return result is not False

    def _maybe_anchor_queue_segment_pose(self, idx, total, target_x, target_y, target_theta, tag=None):
        return self._post_goal_self_localize_after_queue_segment(
            idx, total, target_x, target_y, target_theta, tag=tag)

    def _recover_from_pose_drift(self, context):
        ok, reason = self._check_navigation_pose_health()
        if ok:
            return True

        # Drift-monitor CRITICAL samples are often one pose-graph correction
        # that settles within ~1 s.  Do not turn a recoverable correction into
        # a failed queue/go-home attempt.  Hard TF/pose failures still cancel
        # immediately; soft drift gets a short grace window first.
        base_ok, base_reason = self._check_pose_health()
        soft_drift = (
            base_ok and
            str(reason).startswith('localization drift monitor critical:')
        )
        if soft_drift and self.soft_drift_grace_sec > 0.0:
            logger.warning(
                "%s: transient localization correction observed: %s; "
                "holding the current Nav2 action for up to %.1fs before escalation",
                context, reason, self.soft_drift_grace_sec)
            interval = 0.25
            checks = max(1, int(math.ceil(self.soft_drift_grace_sec / interval)))
            healthy_samples = 0
            for _ in range(checks):
                time.sleep(interval)
                base_ok, base_reason = self._check_pose_health()
                drift_ok, drift_reason = self._localization_drift_health()
                if base_ok and drift_ok:
                    healthy_samples += 1
                    if healthy_samples >= self.soft_drift_healthy_samples:
                        logger.info(
                            "%s: localization correction settled without canceling Nav2",
                            context)
                        return True
                else:
                    healthy_samples = 0
                    if not base_ok:
                        reason = base_reason
                        break
                    reason = drift_reason

        msg = f"{context}: {reason}"
        self.navigator.cancelTask()
        self._mark_pose_untrusted(msg)
        logger.warning(
            "Navigation cancelled because localization remained unhealthy: %s; "
            "waiting for pose to settle before retry", msg)

        healthy_samples = 0
        last_reason = reason
        for _ in range(8):
            time.sleep(0.25)
            ok, last_reason = self._check_navigation_pose_health()
            if ok:
                healthy_samples += 1
                if healthy_samples >= 3:
                    try:
                        self.navigator.clearLocalCostmap()
                    except Exception as error:
                        logger.warning(
                            "Failed to clear local costmap after pose correction: %s", error)
                    self._mark_pose_trusted(
                        f"{context}: pose stabilized after correction")
                    logger.warning(
                        "%s: pose stabilized after correction; current Nav2 "
                        "attempt remains canceled and may be retried", context)
                    return False
            else:
                healthy_samples = 0

        logger.error(
            "%s: localization did not stabilize after cancellation: %s",
            context, last_reason)
        return False

    def _wheel_odom_callback(self, msg):
        with self._wheel_odom_lock:
            self._latest_wheel_odom = msg

    @staticmethod
    def _yaw_from_odom(msg: Odometry):
        q = msg.pose.pose.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _get_latest_wheel_pose(self):
        with self._wheel_odom_lock:
            msg = self._latest_wheel_odom
        if msg is None:
            return None
        return (
            float(msg.pose.pose.position.x),
            float(msg.pose.pose.position.y),
            self._yaw_from_odom(msg),
        )

    def _get_latest_odom_pose(self, max_age=None):
        with self._odom_lock:
            msg = self._latest_odom
            received_at = self._latest_odom_time
        if msg is None:
            return None
        if (
            max_age is not None and
            (not 0.0 <= time.monotonic() - received_at <= max(0.0, float(max_age)) or
             not -0.05 <= time.time() - (
                 msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9) <= float(max_age))
        ):
            return None
        return (
            float(msg.pose.pose.position.x),
            float(msg.pose.pose.position.y),
            self._yaw_from_odom(msg),
        )

    def _snapshot_odom_map_baseline(self):
        odom_pose = self._get_latest_odom_pose()
        wheel_pose = self._get_latest_wheel_pose()
        try:
            mx, my, myaw = self.navigator.getCurrentPose()
            map_pose = (float(mx), float(my), float(myaw))
        except Exception:
            map_pose = None
        return {
            'odom': odom_pose,
            'wheel': wheel_pose,
            'map': map_pose,
            'time': time.time(),
        }

    def _wheel_map_divergence(self, baseline):
        if not baseline or baseline.get('map') is None:
            return 0.0, None, 0.0
        source_key = 'odom' if baseline.get('odom') is not None else 'wheel'
        if source_key == 'odom':
            odom_pose = self._get_latest_odom_pose()
        else:
            odom_pose = self._get_latest_wheel_pose()
        if odom_pose is None or baseline.get(source_key) is None:
            return 0.0, None, 0.0
        ox0, oy0, oyaw0 = baseline[source_key]
        mx0, my0, myaw0 = baseline['map']
        ox, oy, oyaw = odom_pose
        try:
            mx, my, myaw = self.navigator.getCurrentPose()
            mx, my, myaw = float(mx), float(my), float(myaw)
        except Exception:
            return 0.0, None, 0.0
        wheel_travel = self._distance_xy(ox0, oy0, ox, oy)
        expected_mx = mx0 + (ox - ox0)
        expected_my = my0 + (oy - oy0)
        expected_myaw = self._normalize_angle(myaw0 + (oyaw - oyaw0))
        divergence = self._distance_xy(mx, my, expected_mx, expected_my)
        return divergence, (expected_mx, expected_my, expected_myaw), wheel_travel

    def _maybe_correct_map_pose_from_wheel_odom(self, context, baseline):
        logger.debug(
            "%s: odom/map Cartographer trajectory re-seeding is disabled",
            context)
        return True

    def _maybe_correct_map_pose_from_wheel_odom_locked(
            self, context, baseline):
        """When wheel odom and map pose diverge, re-seed Cartographer from wheel delta."""
        if not self.queue_odom_map_fusion_enabled:
            return True
        now = time.time()
        if now - self._last_odom_map_fusion_time < self.queue_odom_map_fusion_cooldown_sec:
            return True
        divergence, expected_pose, wheel_travel = self._wheel_map_divergence(baseline)
        if expected_pose is None:
            return True
        if wheel_travel < self.queue_odom_map_fusion_min_travel_m:
            return True
        if divergence < self.queue_odom_map_divergence_threshold_m:
            return True
        if not self._wait_initialpose_subscriber(timeout_sec=1.0):
            logger.warning("%s: odom/map fusion skipped (no initialpose subscriber)", context)
            return False
        ex, ey, etheta = expected_pose
        logger.warning(
            "%s: correcting Cartographer pose from odom prediction (divergence=%.2fm travel=%.2fm) "
            "-> (%.2f, %.2f, %.2f)",
            context, divergence, wheel_travel, ex, ey, etheta)
        self.navigator.setInitialPoseByPoint(ex, ey, etheta)
        self._last_odom_map_fusion_time = now
        self._last_pose_health_sample = None
        time.sleep(1.0)
        try:
            self.navigator.clearAllCostmaps()
        except Exception as e:
            logger.warning("%s: costmap clear after odom/map correction failed: %s", context, e)
        return True

    @staticmethod
    def _is_home_tag(tag):
        if tag is None:
            return False
        normalized = str(tag).strip().lower().replace("-", "_")
        return normalized in {"tag0", "tag_0"}

    @staticmethod
    def _normalize_tag(tag):
        return str(tag).strip().lower().replace("-", "_")

    def _load_current_map_points(self):
        if not self.navigation_manager:
            return []
        map_file = self.navigation_manager.get_current_map_file()
        if not map_file:
            return []
        point_file = os.path.splitext(map_file)[0] + ".json"
        if not os.path.exists(point_file):
            return []
        try:
            import json
            with open(point_file, 'r', encoding='utf-8') as f:
                data = json.load(f)
            return data.get('points', [])
        except Exception as e:
            logger.warning("Failed to load map points from %s: %s", point_file, e)
            return []

    def _get_tag_pose(self, normalized_tag):
        for point in self._load_current_map_points():
            tag = self._normalize_tag(point.get('tag', ''))
            if tag == normalized_tag:
                try:
                    return (
                        float(point['x']),
                        float(point['y']),
                        self._normalize_angle(float(point.get('theta', 0.0))))
                except (KeyError, TypeError, ValueError):
                    return None
        return None

    def _segment_heading(self, x1, y1, x2, y2, fallback_theta):
        if self._distance_xy(x1, y1, x2, y2) < self.queue_heading_min_segment:
            return fallback_theta
        return math.atan2(y2 - y1, x2 - x1)

    def _sample_world_path(self, path_points, min_spacing):
        if not path_points:
            return []

        sampled = [tuple(path_points[0])]
        for point in path_points[1:]:
            px, py = float(point[0]), float(point[1])
            if self._distance_xy(sampled[-1][0], sampled[-1][1], px, py) >= min_spacing:
                sampled.append((px, py))

        last_x, last_y = float(path_points[-1][0]), float(path_points[-1][1])
        if self._distance_xy(sampled[-1][0], sampled[-1][1], last_x, last_y) > 1e-3:
            sampled.append((last_x, last_y))
        return sampled

    def _offset_index_along_path(self, path_points, start_idx, offset_distance, direction):
        idx = int(start_idx)
        if not path_points:
            return idx

        step = 1 if direction >= 0 else -1
        remaining = max(0.0, float(offset_distance))
        while 0 <= idx + step < len(path_points) and remaining > 1e-6:
            next_idx = idx + step
            remaining -= self._distance_xy(
                path_points[idx][0], path_points[idx][1],
                path_points[next_idx][0], path_points[next_idx][1]
            )
            idx = next_idx
        return idx

    def _arc_length(self, path_points, start_idx, end_idx):
        if start_idx == end_idx:
            return 0.0
        total = 0.0
        step = 1 if end_idx >= start_idx else -1
        idx = start_idx
        while idx != end_idx and 0 <= idx + step < len(path_points):
            next_idx = idx + step
            total += self._distance_xy(
                path_points[idx][0], path_points[idx][1],
                path_points[next_idx][0], path_points[next_idx][1]
            )
            idx = next_idx
        return total

    def _plan_structured_single_route(self, goal_pose):
        with self._static_map_lock:
            if not self._static_map_received:
                logger.info("Structured single route skipped because static map is not ready")
                return None

        current_x, current_y, current_theta = self.navigator.getCurrentPose()
        goal_x = float(goal_pose['x'])
        goal_y = float(goal_pose['y'])
        goal_theta = self._normalize_angle(float(goal_pose.get('theta', 0.0)))
        path_points = self.static_map_checker.find_path(current_x, current_y, goal_x, goal_y)
        if not path_points or len(path_points) < 3:
            logger.info("Structured single route skipped because no static-map path is available")
            return None

        sampled = self._sample_world_path(path_points, self.single_narrow_sample_step)
        if len(sampled) < 3:
            return None

        clearances = [
            self.static_map_checker.get_clearance_world(point[0], point[1])
            for point in sampled
        ]
        positive_clearances = [c for c in clearances if c > 0.0]
        min_clearance = min(positive_clearances) if positive_clearances else float("inf")
        geometry_force_structured = min_clearance <= self.single_narrow_clearance_threshold
        if not self.single_structured_nav_enabled and not geometry_force_structured:
            return None
        narrow_flags = [
            0.0 < clearance <= self.single_narrow_clearance_threshold
            for clearance in clearances
        ]

        raw_segments = []
        start_idx = None
        for idx, is_narrow in enumerate(narrow_flags):
            if is_narrow and start_idx is None:
                start_idx = idx
            elif not is_narrow and start_idx is not None:
                end_idx = idx - 1
                if self._arc_length(sampled, start_idx, end_idx) >= self.single_narrow_min_segment_length:
                    raw_segments.append((start_idx, end_idx))
                start_idx = None
        if start_idx is not None:
            end_idx = len(sampled) - 1
            if self._arc_length(sampled, start_idx, end_idx) >= self.single_narrow_min_segment_length:
                raw_segments.append((start_idx, end_idx))

        forced_candidate_indices = []
        if geometry_force_structured and sampled and positive_clearances:
            min_idx = min(
                range(len(clearances)),
                key=lambda idx: clearances[idx] if clearances[idx] > 0.0 else float("inf")
            )
            force_entry_offset = max(self.single_narrow_entry_offset, 0.80)
            force_exit_offset = max(self.single_narrow_exit_offset, 0.80)
            entry_idx = self._offset_index_along_path(
                sampled, min_idx, force_entry_offset, -1)
            exit_idx = self._offset_index_along_path(
                sampled, min_idx, force_exit_offset, 1)
            center_window_start = max(0, min(entry_idx, exit_idx))
            center_window_end = min(len(sampled) - 1, max(entry_idx, exit_idx))
            center_idx = max(
                range(center_window_start, center_window_end + 1),
                key=lambda idx: clearances[idx] if clearances[idx] > 0.0 else -1.0
            )
            forced_candidate_indices = [entry_idx, center_idx, exit_idx]

        if not raw_segments and not forced_candidate_indices:
            logger.info("Structured single route found no narrow passages; using direct NavToPose")
            return None

        merged_segments = []
        for seg_start, seg_end in raw_segments:
            if not merged_segments:
                merged_segments.append([seg_start, seg_end])
                continue
            prev_start, prev_end = merged_segments[-1]
            gap = self._arc_length(sampled, prev_end, seg_start)
            if gap <= self.single_narrow_segment_merge_gap:
                merged_segments[-1][1] = seg_end
            else:
                merged_segments.append([seg_start, seg_end])

        candidate_indices = []
        for seg_start, seg_end in merged_segments:
            entry_idx = self._offset_index_along_path(
                sampled, seg_start, self.single_narrow_entry_offset, -1)
            center_idx = max(
                range(seg_start, seg_end + 1),
                key=lambda idx: clearances[idx] if clearances[idx] > 0.0 else -1.0
            )
            exit_idx = self._offset_index_along_path(
                sampled, seg_end, self.single_narrow_exit_offset, 1)
            candidate_indices.extend([entry_idx, center_idx, exit_idx])

        candidate_indices = sorted(set(
            idx for idx in candidate_indices if 0 < idx < len(sampled) - 1
        ))
        if forced_candidate_indices:
            candidate_indices = sorted(set(
                candidate_indices +
                [idx for idx in forced_candidate_indices if 0 < idx < len(sampled) - 1]
            ))
        if not candidate_indices:
            return None

        structured = []
        anchor_x, anchor_y = current_x, current_y
        for idx in candidate_indices:
            px, py = sampled[idx]
            if self._distance_xy(anchor_x, anchor_y, px, py) < self.single_narrow_min_subgoal_spacing:
                continue
            if self._distance_xy(px, py, goal_x, goal_y) < self.single_narrow_min_subgoal_spacing:
                continue
            structured.append([px, py, goal_theta])
            anchor_x, anchor_y = px, py

        structured.append([goal_x, goal_y, goal_theta])
        if len(structured) <= 1:
            return None

        for idx in range(len(structured) - 1):
            structured[idx][2] = self._segment_heading(
                structured[idx][0], structured[idx][1],
                structured[idx + 1][0], structured[idx + 1][1],
                goal_theta
            )
            structured[idx][2] = self._normalize_angle(structured[idx][2])

        logger.info(
            "Structured single route built from static map (geometry_force=%s): narrow_segments=%d, subgoals=%s",
            geometry_force_structured,
            len(merged_segments),
            ", ".join(
                f"({x:.2f}, {y:.2f}, {theta:.2f})" for x, y, theta in structured
            )
        )
        return [tuple(point) for point in structured]

    def _prepare_queue_waypoints(self, *args, **kwargs):
        return self.task_manager._prepare_queue_waypoints(*args, **kwargs)
    def _maybe_refine_queue_final_pose(self, *args, **kwargs):
        return self.task_manager._maybe_refine_queue_final_pose(*args, **kwargs)
    def _finalize_single_goal_pose(self, *args, **kwargs):
        return self.task_manager._finalize_single_goal_pose(*args, **kwargs)
    def _wait_current_task_result(self, *args, **kwargs):
        return self.task_manager._wait_current_task_result(*args, **kwargs)
    def _publish_direct_cmd(self, *args, **kwargs):
        return self.task_manager._publish_direct_cmd(*args, **kwargs)
    def _stop_direct_cmd(self, *args, **kwargs):
        return self.task_manager._stop_direct_cmd(*args, **kwargs)
    def _direct_align_yaw(self, *args, **kwargs):
        return self.task_manager._direct_align_yaw(*args, **kwargs)
    def _direct_forward(self, *args, **kwargs):
        return self.task_manager._direct_forward(*args, **kwargs)
    def _direct_align_home_yaw(self, *args, **kwargs):
        return self.task_manager._direct_align_home_yaw(*args, **kwargs)
    def _direct_align_home_back_in_yaw(self, *args, **kwargs):
        return self.task_manager._direct_align_home_back_in_yaw(*args, **kwargs)
    def _home_dock_pose_error(self, *args, **kwargs):
        return self.task_manager._home_dock_pose_error(*args, **kwargs)
    def _home_dock_approach_pose(self, *args, **kwargs):
        return self.task_manager._home_dock_approach_pose(*args, **kwargs)
    def _prepare_home_docking_pose(self, *args, **kwargs):
        return self.task_manager._prepare_home_docking_pose(*args, **kwargs)
    def _ensure_home_docking_pose(self, *args, **kwargs):
        return self.task_manager._ensure_home_docking_pose(*args, **kwargs)
    def _maybe_refine_queue_segment_pose(self, *args, **kwargs):
        return self.task_manager._maybe_refine_queue_segment_pose(*args, **kwargs)
    def _wait_queue_segment_idle(self, *args, **kwargs):
        return self.task_manager._wait_queue_segment_idle(*args, **kwargs)
    def _queue_target_has_path(self, *args, **kwargs):
        return self.task_manager._queue_target_has_path(*args, **kwargs)
    def _is_queue_segment_stuck(self, *args, **kwargs):
        return self.task_manager._is_queue_segment_stuck(*args, **kwargs)
    def _queue_clearance_snapshot(self, *args, **kwargs):
        return self.task_manager._queue_clearance_snapshot(*args, **kwargs)
    def _queue_side_clearances(self, *args, **kwargs):
        return self.task_manager._queue_side_clearances(*args, **kwargs)
    def _log_queue_doorway_diagnostic(self, *args, **kwargs):
        return self.task_manager._log_queue_doorway_diagnostic(*args, **kwargs)
    def _log_queue_nav2_failure_diagnostic(self, *args, **kwargs):
        return self.task_manager._log_queue_nav2_failure_diagnostic(*args, **kwargs)
    def _finalize_queue_segment_pose(self, *args, **kwargs):
        return self.task_manager._finalize_queue_segment_pose(*args, **kwargs)
    def _finalize_queue_segment_pose_impl(self, *args, **kwargs):
        return self.task_manager._finalize_queue_segment_pose_impl(*args, **kwargs)
    def _verify_queue_segment_arrival(self, *args, **kwargs):
        return self.task_manager._verify_queue_segment_arrival(*args, **kwargs)
    def _queue_recovery_spin_delta(self, *args, **kwargs):
        return self.task_manager._queue_recovery_spin_delta(*args, **kwargs)
    def _queue_snapshot_is_doorway_open(self, *args, **kwargs):
        return self.task_manager._queue_snapshot_is_doorway_open(*args, **kwargs)
    def _run_queue_doorway_centering_assist(self, *args, **kwargs):
        return self.task_manager._run_queue_doorway_centering_assist(*args, **kwargs)
    def _queue_waypoint_label(self, *args, **kwargs):
        return self.task_manager._queue_waypoint_label(*args, **kwargs)
    def _is_queue_critical_waypoint(self, *args, **kwargs):
        return self.task_manager._is_queue_critical_waypoint(*args, **kwargs)
    def _set_last_queue_summary(self, *args, **kwargs):
        return self.task_manager._set_last_queue_summary(*args, **kwargs)
    def _get_last_queue_summary(self, *args, **kwargs):
        return self.task_manager._get_last_queue_summary(*args, **kwargs)
    def _queue_skip_or_fail_segment(self, *args, **kwargs):
        return self.task_manager._queue_skip_or_fail_segment(*args, **kwargs)
    def _run_queue_stuck_recovery(self, *args, **kwargs):
        return self.task_manager._run_queue_stuck_recovery(*args, **kwargs)
    def _run_queue_waypoints_sequentially(self, *args, **kwargs):
        return self.task_manager._run_queue_waypoints_sequentially(*args, **kwargs)
    def _log_request(self):
        if request.method == 'POST':
            data = request.get_json(silent=True)
            logger.info(f"[POST] {request.path} Body: {data}")

    def _setup_routes(self):
        self.app.before_request(self._log_request)
        # 基础控制
        self.app.add_url_rule('/navigate_to_pose', view_func=self._handle_navigate_to_pose, methods=['POST'])
        self.app.add_url_rule('/follow_waypoints', view_func=self._handle_follow_waypoints, methods=['POST'])
        self.app.add_url_rule('/cancel_navigation', view_func=self._handle_cancel_navigation, methods=['POST'])
        self.app.add_url_rule('/go_home', view_func=self._handle_go_home, methods=['POST'])
        # 状态查询
        self.app.add_url_rule('/nav_state', view_func=self._handle_get_nav_state, methods=['GET'])
        self.app.add_url_rule('/ack_task_result', view_func=self._handle_ack_task_result, methods=['POST'])
        self.app.add_url_rule('/slam_state', view_func=self._handle_get_slam_state, methods=['GET'])
        self.app.add_url_rule('/depth_obstacle_status', view_func=self._handle_get_depth_obstacle_status, methods=['GET'])
        self.app.add_url_rule('/current_pose', view_func=self._handle_get_current_pose, methods=['GET'])
        self.app.add_url_rule('/current_scan', view_func=self._handle_get_current_scan, methods=['GET'])
        self.app.add_url_rule('/map_files', view_func=self._handle_list_map_files, methods=['GET'])
        self.app.add_url_rule('/map_files/<filename>', view_func=self._handle_get_map_file, methods=['GET'])
        # 建图与地图管理
        self.app.add_url_rule('/start_mapping', view_func=self._handle_start_mapping, methods=['POST'])
        self.app.add_url_rule('/update_mapping', view_func=self._handle_update_mapping, methods=['POST'])
        self.app.add_url_rule('/save_map', view_func=self._handle_save_map, methods=['POST'])
        self.app.add_url_rule('/change_map', view_func=self._handle_change_map, methods=['POST'])
        self.app.add_url_rule('/check_reachability', view_func=self._handle_check_reachability, methods=['POST'])
        self.app.add_url_rule('/set_initial_pose', view_func=self._handle_set_initial_pose, methods=['POST'])
        self.app.add_url_rule('/logs', view_func=self._handle_get_logs, methods=['GET'])


    # --- API 处理逻辑 ---

    def _handle_get_logs(self):
        with self._log_lock:
            return jsonify({'logs': list(self.log_buffer)}), 200

    def _handle_list_map_files(self):
        """List downloadable map bundles without exposing arbitrary robot files."""
        try:
            bundles = {}
            for filename in os.listdir(MAP_BASE_DIR):
                if os.path.basename(filename) != filename:
                    continue
                suffix = next((item for item in MAP_SYNC_SUFFIXES if filename.endswith(item)), None)
                if suffix and os.path.isfile(os.path.join(MAP_BASE_DIR, filename)):
                    bundles.setdefault(filename[:-len(suffix)], []).append(filename)
            maps = [
                {'name': name, 'files': sorted(files)}
                for name, files in sorted(bundles.items())
                if any(item.endswith('.yaml') for item in files)
            ]
            return jsonify({'maps': maps}), 200
        except OSError as error:
            logger.warning('Cannot list map files: %s', error)
            return jsonify({'error': 'map_directory_unavailable'}), 503

    def _handle_get_map_file(self, filename):
        """Download one whitelisted file from MAP_BASE_DIR only."""
        if (
            os.path.basename(filename) != filename or
            not filename.endswith(MAP_SYNC_SUFFIXES) or
            not os.path.isfile(os.path.join(MAP_BASE_DIR, filename))
        ):
            return jsonify({'error': 'map_file_not_found'}), 404
        return send_from_directory(MAP_BASE_DIR, filename, as_attachment=True)

    def _handle_set_initial_pose(self):
        generation = None
        data = request.get_json() or {}
        pose = data.get('pose')
        if not pose:
            return jsonify({'error': 'No pose'}), 400

        # /initialpose is destructive in the current Cartographer integration:
        # it finishes the active trajectory before the replacement is scan
        # validated.  Never allow UI/API timing to restart localization while
        # Nav2 (or docking/undocking) is still moving the robot.  The caller
        # should retry the same pose after nav_state becomes idle.
        task_manager = getattr(self, 'task_manager', None)
        task_active = bool(task_manager and task_manager.active.is_set())
        current_state = self._get_state()
        motion_state = current_state in (
            RobotState.NAVIGATING,
            RobotState.CANCELLING,
            RobotState.DOCKING,
            RobotState.LEAVING_CHARGER,
        )
        if task_active or motion_state:
            logger.warning(
                "Manual initial pose rejected while robot task is active: "
                "state=%s task_active=%s", current_state, task_active)
            return jsonify({
                'accepted': False,
                'error_code': 'ROBOT_TASK_ACTIVE',
                'retryable': True,
                'message': 'Stop/wait for the active navigation task before relocalization.',
            }), 409
        if self._localization_switching.is_set():
            return jsonify({
                'accepted': False,
                'error_code': 'LOCALIZATION_BUSY',
                'retryable': True,
                'message': 'A localization transition is already in progress.',
            }), 409
        try:
            x = float(pose['x'])
            y = float(pose['y'])
            theta = self._normalize_angle(float(pose['theta']))
            previous_pose = None
            status = self._get_localization_status()
            if (
                status.get('navigation_ready')
                and status.get('config') == NAVIGATION_LOCALIZATION_CONFIG
                and not status.get('switching')
                and self._pose_trusted.is_set()
            ):
                try:
                    candidate = tuple(
                        float(value)
                        for value in self.navigator.getCurrentPose())
                    if all(math.isfinite(value) for value in candidate):
                        previous_pose = candidate
                except Exception as error:
                    logger.warning(
                        "Manual initial pose cannot cache rollback pose: %s",
                        error)
            generation = self._begin_localization_transition(
                "manual_initial_pose_pending", NAVIGATION_LOCALIZATION_CONFIG)
            threading.Thread(
                target=self._apply_manual_initial_pose,
                args=(x, y, theta, generation, previous_pose),
                name="ManualRelocalization",
                daemon=True).start()
            if self._get_state() == RobotState.ERROR:
                self._set_state(RobotState.IDLE)
            logger.info(
                "Manual initial pose requested: x=%.3f, y=%.3f, theta=%.3f",
                x, y, theta)
            return jsonify({'status': 'pending', 'switch_pending': True}), 200
        except Exception as e:
            if generation is not None:
                self._prepare_startup_relocalization_retry(
                    generation, "manual initial pose handler exception")
                self._mark_pose_untrusted(
                    f"manual initial pose handler exception: {e}",
                    generation)
            cached_pose = self._get_cached_reported_pose()
            if cached_pose:
                age_sec = max(0.0, time.time() - cached_pose.pop('stamp', time.time()))
                return jsonify({
                    'status': 'success',
                    'localized': False,
                    'stale': True,
                    'reason': f'current pose lookup failed ({e}); showing cached pose age {age_sec:.1f}s',
                    'pose': cached_pose
                }), 200
            return jsonify({'error': str(e)}), 500

    def _handle_get_nav_state(self):

        motion = self._get_motion_snapshot()
        state = self._resolve_operational_state(motion)
        docking_status = self.docking_client.get_status() if self.docking_client else None
        internal_state = self._get_internal_state_value()
        nav_task_active = self._nav_task_active.is_set()
        navigation_status = self._get_navigation_status_snapshot()
        is_busy = nav_task_active or state not in (
            RobotState.IDLE, RobotState.CHARGING)
        return jsonify({
            'build_id': NAVIGATION_BUILD_ID,
            'state': state.value,
            'is_busy': is_busy,
            'internal_state': internal_state,
            'task_state': internal_state,
            'nav_task_active': nav_task_active,
            'navigation': {
                'task_active': nav_task_active,
                'phase': navigation_status['phase'],
                'last_result': navigation_status['last_result'],
                'last_finished_at': navigation_status['last_finished_at'],
                'recovery': self.task_manager.recovery_snapshot(),
                'health': self.task_manager.health_snapshot(),
                'continuation': self.task_manager.continuation_snapshot(),
                'nav2_active': motion['nav_action_active'],
                'cmd_vel_active': motion['cmd_vel_active'],
                'authoritative': True,
            },
            'task_result': self.task_manager.get_task_result(request.args.get('attempt_id')),
            'pending_task_results': self.task_manager.get_pending_task_results(),
            'docking_status': docking_status,
            'charge_signal_active': self._charge_signal_status(),
            'dock_departure_pending': self._dock_departure_pending,
            'motion': motion,
            'localization': self._get_localization_client_status(),
            'localization_drift': self._localization_drift_status_snapshot(),
            'last_queue_summary': self._get_last_queue_summary(),
        }), 200
    def _handle_ack_task_result(self):
        data = request.get_json(silent=True) or {}
        attempt_id = data.get('attempt_id')
        if not attempt_id:
            return jsonify({'status': 'error', 'error': 'attempt_id is required'}), 400
        if not self.task_manager.acknowledge_task_result(str(attempt_id)):
            return jsonify({'status': 'error', 'error': 'task result not found'}), 404
        return jsonify({'status': 'success'}), 200


    def _depth_obstacle_status_payload(self):
        status, status_age = self._depth_status_snapshot()
        gate_error = self._depth_obstacle_error()
        detail = self._depth_status_detail(gate_error or 'ready')
        detail['ready'] = gate_error is None
        if gate_error is None:
            detail['state'] = 'ready'
        elif gate_error == 'depth_false_obstacle':
            detail['state'] = 'false_obstacle'
        elif detail.get('reason') == 'stale':
            detail['state'] = 'stale'
        else:
            detail['state'] = 'not_ready'
        detail['status_age'] = round(status_age, 3) if math.isfinite(status_age) else None
        detail['gate_error'] = gate_error
        if isinstance(status, dict):
            detail['status'] = status
        return detail

    def _handle_get_depth_obstacle_status(self):
        return jsonify(self._depth_obstacle_status_payload()), 200

    def _handle_get_current_pose(self):
        depth_status = self._depth_obstacle_status_payload()
        depth = {
            'ready': depth_status['ready'],
            'state': depth_status['state'],
            'reason': depth_status.get('reason', ''),
            'status_age': depth_status['status_age'],
        }
        try:
           if not self.navigator.tf_buffer.can_transform(
                   'map', 'base_link', rclpy.time.Time()):
               cached_pose = self._get_cached_reported_pose()
               if cached_pose:
                   age_sec = max(0.0, time.time() - cached_pose.pop('stamp', time.time()))
                   return jsonify({
                       'status': 'success',
                       'localized': False,
                       'stale': True,
                       'reason': f'TF map->base_link unavailable; showing cached pose age {age_sec:.1f}s',
                       'pose': cached_pose,
                       'depth': depth,
                   }), 200
               return jsonify({
                   'status': 'unlocalized',
                   'localized': False,
                   'stale': False,
                   'reason': 'TF map->base_link unavailable',
                   'pose': None,
                   'depth': depth,
               }), 200
           x, y, yaw = self.navigator.getCurrentPose()
           localized = all(math.isfinite(v) for v in (x, y, yaw))
           status = 'success' if localized else 'unlocalized'
           reason = '' if localized else 'pose has non-finite coordinates'
           if localized:
               self._try_recover_startup_localization_ready(
                   "current_pose poll")
               localization = self._get_localization_status()
               if not localization.get('pose_trusted') or not localization.get('navigation_ready'):
                   localized = False
                   status = 'unlocalized'
                   reason = 'AMCL pose is not trusted for navigation'
               else:
                   self._cache_reported_pose(x, y, yaw)
           return jsonify({
               'status': status,
               'localized': localized,
               'stale': False,
               'reason': reason,
               'pose': {'x': x, 'y': y, 'theta': yaw} if localized else None,
               'depth': depth,
           }), 200
        except Exception as e:
            return jsonify({'error': str(e), 'depth': depth}), 500

    def _handle_get_current_scan(self):
        """Return only the newest scan; HTTP requests cannot accumulate old frames."""
        with self._scan_lock:
            scan = self._last_scan
            received_at = self._last_scan_time
        if scan is None:
            return jsonify({'error': 'scan_not_ready'}), 503

        def json_number(value):
            """Keep the browser response valid JSON when a laser return is NaN/Inf."""
            try:
                value = float(value)
                return value if math.isfinite(value) else None
            except (TypeError, ValueError):
                return None

        return jsonify({
            'angle_min': json_number(scan.angle_min),
            'angle_increment': json_number(scan.angle_increment),
            'range_min': json_number(scan.range_min),
            'range_max': json_number(scan.range_max),
            'ranges': [json_number(value) for value in scan.ranges],
            'age': max(0.0, time.time() - received_at),
        }), 200

    def _navigation_request_allowed(self):
        """Allow new nav after ERROR once the previous nav thread has finished."""
        return self.task_manager.request_allowed()

    def _handle_navigate_to_pose(self):
        data = request.get_json() or {}
        replay = self.task_manager.request_replay(data, 'NAVIGATION')
        if replay:
            return jsonify(replay[0]), replay[1]
        if not self._navigation_request_allowed():
            return jsonify({'accepted': False, 'retryable': True,
                            'error_code': 'robot_busy', 'error': 'Robot is busy'}), 409
        depth_error = self._depth_required_navigation_error()
        if depth_error:
            return depth_error
        localization_error = self._localization_required_navigation_error(
            "navigate_to_pose precheck")
        if localization_error:
            return localization_error
        data = request.get_json() or {}
        pose = data.get('pose')
        if not pose: return jsonify({'error': 'No pose'}), 400
        if not isinstance(pose, dict) or ('revisit' in pose and not isinstance(pose['revisit'], bool)):
            return jsonify({'accepted': False, 'error': 'Invalid pose or revisit flag'}), 400
        
        task_context = {
            'task_id': data.get('task_id'),
            'task_point_index': data.get('task_point_index'),
            'task_point_name': data.get('task_point_name'),
            'attempt_id': data.get('attempt_id'),
            'task_kind': 'NAVIGATION',
            'request_pose': dict(pose),
        }
        if not self.task_manager.start_single(pose, task_context):
            replay = self.task_manager.request_replay(data, 'NAVIGATION')
            if replay:
                return jsonify(replay[0]), replay[1]
            return jsonify({'accepted': False, 'retryable': True,
                            'error_code': 'robot_busy', 'error': 'Robot is busy'}), 409
        return jsonify({'status': 'success', 'accepted': True})
    
    def _handle_follow_waypoints(self):
        if not self._navigation_request_allowed():
            return jsonify({'accepted': False, 'retryable': True,
                            'error_code': 'robot_busy', 'error': 'Robot is busy'}), 409
        depth_error = self._depth_required_navigation_error()
        if depth_error:
            return depth_error
        localization_error = self._localization_required_navigation_error(
            "follow_waypoints precheck")
        if localization_error:
            return localization_error
        data = request.get_json() or {}
        raw_waypoints = data.get('pose')
        if not isinstance(raw_waypoints, list): return jsonify({'error': 'Invalid format'}), 400

        processed = []
        for waypoint in raw_waypoints:
            if not isinstance(waypoint, dict):
                return jsonify({'error': 'Invalid waypoint entry'}), 400
            processed.append({
                'x': float(waypoint['x']),
                'y': float(waypoint['y']),
                'theta': float(waypoint.get('theta', 0.0)),
                'tag': waypoint.get('tag')
            })

        queue_request = {
            'waypoints': processed,
            'home_pose': data.get('home_pose')
        }
        logger.info(f"[API] 接收到 {len(processed)} 个路径点任务")
        if not self.task_manager.start_waypoints(queue_request):
            return jsonify({'accepted': False, 'retryable': True,
                            'error_code': 'robot_busy', 'error': 'Robot is busy'}), 409
        return jsonify({'status': 'success', 'accepted': True})

    def _handle_go_home(self):
        data = request.get_json() or {}
        duration = data.get('max_duration_sec', 600.0)
        if (isinstance(duration, bool) or not isinstance(duration, (int, float)) or
                not math.isfinite(duration) or not 1.0 <= duration <= 600.0):
            return jsonify({'error': 'max_duration_sec must be between 1 and 600'}), 400
        expires = data.get('deadline_unix')
        if expires is not None and (isinstance(expires, bool) or
                not isinstance(expires, (int, float)) or not math.isfinite(expires)):
            return jsonify({'error': 'deadline_unix must be finite'}), 400
        request_deadline = time.monotonic() + min(
            duration, max(0.0, expires - time.time()) if expires is not None else duration)
        replay = self.task_manager.request_replay(data, 'RETURN_HOME')
        if replay:
            return jsonify(replay[0]), replay[1]
        if not self._navigation_request_allowed():
            return jsonify({'accepted': False, 'retryable': True,
                            'error_code': 'robot_busy', 'error': 'Robot is busy'}), 409
        depth_error = self._depth_required_navigation_error()
        if depth_error:
            return depth_error
        localization_error = self._localization_required_navigation_error(
            "go_home precheck")
        if localization_error:
            return localization_error
        data = request.get_json() or {}
        pose = data.get('pose')
        if not pose: return jsonify({'error': 'No pose'}), 400

        duration = min(duration, request_deadline - time.monotonic())
        if duration <= 0:
            return jsonify({'error_code': 'RETURN_HOME_TIMEOUT', 'error': 'Return-home budget expired'}), 409

        task_context = {
            'task_id': data.get('task_id'),
            'task_point_index': data.get('task_point_index'),
            'attempt_id': data.get('attempt_id'),
            'task_kind': 'RETURN_HOME',
            'max_duration_sec': float(duration),
            'request_pose': dict(pose),
            'partial_failure': data.get('partial_failure'),
        }
        if not self.task_manager.start_go_home(pose, task_context):
            replay = self.task_manager.request_replay(data, 'RETURN_HOME')
            if replay:
                return jsonify(replay[0]), replay[1]
            return jsonify({'accepted': False, 'retryable': True,
                            'error_code': 'robot_busy', 'error': 'Robot is busy'}), 409
        return jsonify({'status': 'success', 'accepted': True})

    def _handle_check_reachability(self):
        """
        检查目标点位是否可达
        
        注意：当前实现使用 Nav2 的 compute_path_to_pose action，
        该 action 使用 global_costmap 进行路径规划。
        global_costmap 包含以下层：
        - static_layer: 静态地图（从 .pgm 文件加载）
        - obstacle_layer: 动态障碍物（激光扫描检测到的临时障碍物）
        - inflation_layer: 膨胀层
        
        如果只想基于静态地图检测可达性（不考虑临时障碍物），
        可以通过 use_static_map_only 参数控制。
        """
        data = request.get_json() or {}
        pose = data.get('pose')
        start_pose = data.get('start_pose')  # 新增：允许指定起点
        
        if not pose: return jsonify({'error': 'No pose'}), 400
        
        # 可选参数：是否只使用静态地图（默认 True，即忽略临时障碍物）
        use_static_map_only = data.get('use_static_map_only', True)

        try:
            # 确定起点坐标
            if start_pose:
                x_start = start_pose['x']
                y_start = start_pose['y']
                logger.info(f"Using provided start_pose for reachability check: {x_start}, {y_start}")
            else:
                x_start, y_start, _ = self.navigator.getCurrentPose()
                logger.info(f"Using current robot pose as start: {x_start}, {y_start}")
            
            # Start pose (ROS 格式)
            start = PoseStamped()
            start.header.frame_id = 'map'
            start.header.stamp = self.navigator.get_clock().now().to_msg()
            start.pose.position.x = x_start
            start.pose.position.y = y_start
            
            # Goal pose (ROS 格式)
            goal = PoseStamped()
            goal.header.frame_id = 'map'
            goal.header.stamp = self.navigator.get_clock().now().to_msg()
            goal.pose.position.x = pose['x']
            goal.pose.position.y = pose['y']
            theta = pose.get('theta', 0.0)
            goal.pose.orientation.z = math.sin(theta / 2.0)
            goal.pose.orientation.w = math.cos(theta / 2.0)
            
            if use_static_map_only:
                # 使用静态地图进行可达性检测（不考虑临时障碍物，但包含膨胀层）
                logger.debug("Using static map only for reachability check")
                
                # 检查静态地图是否已接收
                with self._static_map_lock:
                    if not self._static_map_received:
                        return jsonify({'error': 'Static map not yet received'}), 503
                
                # 使用静态地图检测器进行路径规划（内部已处理膨胀）
                path_points_world = self.static_map_checker.find_path(
                    x_start, y_start,
                    pose['x'], pose['y']
                )
                
                if path_points_world:
                    # 转换为前端格式
                    path_points = [{'x': x, 'y': y} for x, y in path_points_world]
                    return jsonify({'status': 'success', 'reachable': True, 'path': path_points})
                else:
                    return jsonify({'status': 'success', 'reachable': False})
            else:
                # 使用 Nav2 原生 global_costmap（包含临时障碍物）
                path = self.navigator.getPath(start, goal, use_start=True)
                if path and len(path.poses) > 0:
                    path_points = [{'x': p.pose.position.x, 'y': p.pose.position.y} for p in path.poses]
                    return jsonify({'status': 'success', 'reachable': True, 'path': path_points})
                else:
                    return jsonify({'status': 'success', 'reachable': False})
        except Exception as e:
            logger.exception(f"Reachability check error: {e}")
            return jsonify({'error': str(e)}), 500



    def _handle_cancel_navigation(self):
        data = request.get_json(silent=True) or {}
        if data.get('attempt_id'):
            self.task_manager.cancel_attempt(data['attempt_id'])
        else:
            self.task_manager.cancel()
        return jsonify({'status': 'success'})

    # --- 线程任务逻辑 ---

    def _move_clear_of_dock(self):
        """从充电桩离开后前进0.8m，避免在墙边触发原地旋转撞墙"""
        try:
            x, y, theta = self.navigator.getCurrentPose()
            clear_x = x + 0.8 * math.cos(theta)
            clear_y = y + 0.8 * math.sin(theta)
            logger.info(f"Dock clearance: moving to ({clear_x:.2f}, {clear_y:.2f})")
            self.navigator.goToPoseByPoint(clear_x, clear_y, theta)
            t0 = time.time()
            while not self.navigator.isTaskComplete() and time.time() - t0 < 12.0:
                if self._get_state() == RobotState.CANCELLING:
                    return
                time.sleep(0.3)
        except Exception as e:
            logger.warning(f"Dock clearance move failed (continuing): {e}")

    def run_navigation_task(self, mode, data):
        self.task_manager.run_navigation_task(mode, data)

    def run_go_home_task(self, pose: dict):
        self.task_manager.run_go_home_task(pose)

    def _handle_get_slam_state(self):
        if not self.navigation_manager:
            return jsonify({
                'state': 'UNAVAILABLE',
                'error': 'navigation_manager_unavailable',
            }), 503
        try:
            status = self.navigation_manager.get_slam_state()
        except Exception as error:
            logger.exception('Unable to read SLAM state: %s', error)
            return jsonify({
                'state': 'ERROR',
                'error': str(error),
            }), 500
        return jsonify(status)

    def _handle_start_mapping(self):
        if not self.navigation_manager:
            return jsonify({'error': 'No manager'}), 500

        # Fresh mapping is an asynchronous state transition. Holding the HTTP
        # request while Cartographer stops/starts made the UI look frozen and
        # encouraged repeated clicks, which in turn repeatedly killed a fresh
        # trajectory before its first node existed.
        with self._relocalization_transaction_lock:
            current = self.navigation_manager.get_slam_state()
            if current.get('state') in (
                    'MAPPING_STARTING', 'MAPPING_WAIT_FIRST_NODE', 'MAPPING'):
                return jsonify({
                    'status': 'accepted',
                    'accepted': True,
                    'already_in_progress': True,
                    **current,
                }), 202

            generation = self._begin_localization_transition(
                "mapping", "mapping")
            self._mark_pose_untrusted(
                "mapping mode started", generation)
            result = self.navigation_manager.request_start_mapping()
            if not result.get('already_in_progress'):
                self._start_bag_record(
                    task_label="mapping",
                    topics=["/scan", "/tf_static", "/imu/data_raw"])

        return jsonify({
            'status': 'accepted',
            **result,
        }), 202
    
    def _handle_update_mapping(self):
        if not self.navigation_manager: return jsonify({'error': 'No manager'}), 500
        
        # 局部地图更新模式记录的数据话题为 /scan
        data = request.get_json() or {}
        name = data.get('map_name', 'map')
        with self._relocalization_transaction_lock:
            generation = self._begin_localization_transition(
                "update_mapping", "update_mapping")
            self._mark_pose_untrusted(
                "update mapping mode started", generation)
            self._start_bag_record(
                task_label="update_mapping",
                topics=["/scan", "/tf_static", "/imu/data_raw"])
            self.navigation_manager.start_update_mapping_launch(
                os.path.join(MAP_BASE_DIR, name))
        return jsonify({'status': 'success'})

    def _handle_save_map(self):
        if not self.navigation_manager:
            return jsonify({
                'status': 'error',
                'error_code': 'navigation_manager_unavailable',
                'error': 'Map saving is unavailable because the manager is not ready.',
                'message': 'Map saving is unavailable because the manager is not ready.',
            }), 503
        data = request.get_json() or {}
        name = data.get('map_name', 'map')
        with self._relocalization_transaction_lock:
            localization = self._get_localization_status()
            if localization.get('mode') not in ('mapping', 'update_mapping'):
                return jsonify({
                    'status': 'error',
                    'error_code': 'map_save_not_allowed_in_localization',
                    'error': (
                        'Map saving is allowed only while mapping or updating '
                        'a map.'),
                    'message': (
                        'Map saving is allowed only while mapping or updating '
                        'a map. The active localization trajectory was left '
                        'untouched.'),
                    'reason': (
                        f"current localization mode is "
                        f"{localization.get('mode')}"),
                    'localization': localization,
                }), 409

            generation = self._begin_localization_transition(
                'map_saving', 'map_saving')
            self._mark_pose_untrusted(
                f'map save started for {name}', generation)
            self._stop_bag_record()
            try:
                raw_result = self.navigation_manager.save_pbstream_and_pgm(
                    os.path.join(MAP_BASE_DIR, name))
            except Exception as error:
                logger.exception("Unexpected map save failure")
                raw_result = {
                    'code': -3,
                    'error_code': 'map_save_failed',
                    'message': f'Unexpected map save failure: {error}',
                }
            localization = self._get_localization_status()

        if isinstance(raw_result, dict):
            save_result = dict(raw_result)
        else:
            save_result = {
                'code': raw_result,
                'message': (
                    'Cartographer state saved.'
                    if raw_result == 0 else
                    f'Cartographer /write_state returned {raw_result}.'),
            }
        try:
            result_code = int(save_result.get('code', -3))
        except (TypeError, ValueError):
            result_code = -3
        result_reason = str(save_result.get('message') or (
            f'Cartographer /write_state returned {result_code}.'))

        if result_code == 0:
            return jsonify({
                'status': 'success',
                'navigation_ready': False,
                'requires_map_reload': True,
                'message': (
                    'Map saved. Load the saved map and complete '
                    'relocalization before navigation.'),
                'localization': localization,
            })

        error_code = str(save_result.get('error_code') or (
            'map_save_timeout' if result_code == -1 else 'map_save_failed'))
        message = (
            f'{result_reason} Load the map again and complete '
            'relocalization before navigation.')
        http_status = (
            503 if error_code == 'map_save_service_unavailable' else
            504 if error_code == 'map_save_timeout' else
            500)
        return jsonify({
            'status': 'error',
            'error_code': error_code,
            'error': message,
            'message': message,
            'reason': result_reason,
            'requires_map_reload': True,
            'localization': localization,
        }), http_status

    def _handle_change_map(self):
        data = request.get_json() or {}
        name = data.get('map_name')
        startup_mode = (
            "navigation_local_initializing"
            if STARTUP_LOCALIZATION_CONFIG == NAVIGATION_LOCALIZATION_CONFIG
            else "startup_global"
        )
        with self._relocalization_transaction_lock:
            generation = self._begin_localization_transition(
                startup_mode, STARTUP_LOCALIZATION_CONFIG)
            self._mark_pose_untrusted(
                f"map changed to {name}", generation)
            # A latched /map from the previous map must not satisfy the new
            # startup pose validation wait.
            with self._static_map_lock:
                old_static_map_subscription = self._static_map_subscription
                self._static_map_subscription = None
                self._static_map_received = False
                self._static_map_received_generation = None
                self._static_map_expected_generation = generation
            if old_static_map_subscription is not None:
                try:
                    self.navigator.destroy_subscription(
                        old_static_map_subscription)
                except Exception as error:
                    logger.warning(
                        "Failed to replace old static map subscription: %s",
                        error)
            changed = self.navigation_manager.change_map(
                os.path.join(MAP_BASE_DIR, name))
            # Recreate the transient-local subscription only after change_map
            # returns. Queued callbacks retain their old generation.
            self._setup_static_map_subscription(generation)
        if changed:
            self._start_pose_restore_for_generation(generation)
            return jsonify({'status': 'success'})
        return jsonify({'error': 'fail'}), 410

    def set_nav_handle(self, navigation_manager: SlamProcessManager):
        if (
                self.navigation_manager is not None
                and self.navigation_manager is not navigation_manager
        ):
            raise RuntimeError('navigation manager is already bound')
        self.navigation_manager = navigation_manager
        self._start_ros_executor()
        self._start_localization_bootstrap()

    def start(self, use_thread=False):
        if not self._executor_started:
            raise RuntimeError('set_nav_handle() must be called before start()')
        if use_thread:
            t = threading.Thread(target=self.app.run, kwargs={'host':self.host, 'port':self.port, 'debug':self.debug, 'use_reloader':False}, daemon=True)
            t.start()
        else:
            self.app.run(host=self.host, port=self.port, debug=self.debug)

    def shutdown(self):
        """先停止 executor 并等待线程退出，再销毁其管理的 ROS 对象。"""
        self._shutdown_requested.set()
        try:
            self.executor.shutdown()
        except Exception:
            logger.exception("Failed to shut down ROS executor")
        if self.spin_thread.is_alive() and threading.current_thread() is not self.spin_thread:
            self.spin_thread.join(timeout=5.0)
        if self.spin_thread.is_alive():
            logger.error("ROS executor thread did not stop within 5 seconds")
            return False
        try:
            if self.docking_client is not None:
                self.docking_client.node.destroy_node()
            self.navigator.destroy_node()
        except Exception:
            logger.exception("Failed to destroy ROS nodes during shutdown")
            return False
        return True

if __name__ == '__main__':
    raise SystemExit('Use the open_server entry point so the map manager is bound first.')
