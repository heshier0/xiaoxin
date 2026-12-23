#!/usr/bin/env python3
# NavigationServer.py
import os
import hashlib
import numpy as np
import time
import threading
import logging
import subprocess
import signal
import shutil
import json
import uuid
from enum import Enum
from collections import deque
from flask import Flask, request, jsonify, render_template, send_from_directory
from flask_cors import CORS

# ROS2 imports
import math
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger, Empty
from std_msgs.msg import Bool, String
from geometry_msgs.msg import PoseStamped, Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from robot_control_node.msg import FootSideState
from sensor_msgs.msg import LaserScan

# External module imports
from rclpy.executors import SingleThreadedExecutor
from action_msgs.msg import GoalStatus, GoalStatusArray
from ament_index_python.packages import get_package_share_directory
from tf2_ros import TransformException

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
from robot_server.navigation_log import emit_event, tf_change
from robot_server.localization_health import evaluate_amcl_freshness
from robot_server.dock_slip import (
    REVERSE_SLIP_BODY_MIN_M, scan_landmarks, scans_coincide, failed_dock_prior, odom_body_motion, pose_within_slip_corridor,
)

from slam_control.site_paths import bag_dir, map_dir, state_dir, log_dir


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
NAVIGATION_BUILD_ID = "xiaoxin-nav-20261221-dock-reanchor-r24"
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
QUEUE_STUCK_BACKUP_TIMEOUT = float(os.environ.get("ROBOT_QUEUE_STUCK_BACKUP_TIMEOUT", "10.0"))
QUEUE_STUCK_BACKUP_REAR_X = float(os.environ.get("ROBOT_QUEUE_STUCK_BACKUP_REAR_X", "-0.24223"))
QUEUE_STUCK_BACKUP_FOOTPRINT_PADDING = float(
    os.environ.get("ROBOT_QUEUE_STUCK_BACKUP_FOOTPRINT_PADDING", "0.025"))
QUEUE_STUCK_BACKUP_SAFETY_MARGIN = float(
    os.environ.get("ROBOT_QUEUE_STUCK_BACKUP_SAFETY_MARGIN", "0.03"))
QUEUE_STUCK_BACKUP_SENSOR_MAX_AGE = float(
    os.environ.get("ROBOT_QUEUE_STUCK_BACKUP_SENSOR_MAX_AGE", "0.35"))
QUEUE_STUCK_BACKUP_PRECHECK_SAMPLES = int(
    os.environ.get("ROBOT_QUEUE_STUCK_BACKUP_PRECHECK_SAMPLES", "3"))
QUEUE_STUCK_SCAN_MAX_AGE = float(os.environ.get("ROBOT_QUEUE_STUCK_SCAN_MAX_AGE", "0.6"))
QUEUE_STUCK_LASER_OFFSET_X = float(os.environ.get("ROBOT_QUEUE_STUCK_LASER_OFFSET_X", "0.29374"))
QUEUE_STUCK_LASER_OFFSET_Y = float(os.environ.get("ROBOT_QUEUE_STUCK_LASER_OFFSET_Y", "-0.003"))
QUEUE_STUCK_LASER_YAW = float(os.environ.get("ROBOT_QUEUE_STUCK_LASER_YAW", "0.0"))
QUEUE_STUCK_LASER_FLIP_Y = _env_flag("ROBOT_QUEUE_STUCK_LASER_FLIP_Y", "true")
QUEUE_OBSTACLE_REPLAN_DISTANCE = float(os.environ.get(
    "ROBOT_QUEUE_OBSTACLE_REPLAN_DISTANCE", "1.80"))
QUEUE_OBSTACLE_EMERGENCY_DISTANCE = float(os.environ.get(
    "ROBOT_QUEUE_OBSTACLE_EMERGENCY_DISTANCE", "0.65"))
QUEUE_OBSTACLE_FRONT_HALF_WIDTH = float(os.environ.get(
    "ROBOT_QUEUE_OBSTACLE_FRONT_HALF_WIDTH", "0.22"))
QUEUE_OBSTACLE_CLEAR_SAMPLES = int(os.environ.get(
    "ROBOT_QUEUE_OBSTACLE_CLEAR_SAMPLES", "3"))
QUEUE_CONTINUE_ON_SEGMENT_FAILURE = _env_flag("ROBOT_QUEUE_CONTINUE_ON_SEGMENT_FAILURE", "true")
QUEUE_MAX_CONSECUTIVE_FAILURES = int(os.environ.get("ROBOT_QUEUE_MAX_CONSECUTIVE_FAILURES", "2"))
QUEUE_DOORWAY_DIAG_ENABLED = _env_flag("ROBOT_QUEUE_DOORWAY_DIAG_ENABLED", "true")
QUEUE_DIAG_HALF_WIDTH = float(os.environ.get("ROBOT_QUEUE_DIAG_HALF_WIDTH", "0.297805"))
SINGLE_STRUCTURED_NAV_ENABLED = _env_flag("ROBOT_SINGLE_STRUCTURED_NAV_ENABLED", "false")
SINGLE_NARROW_CLEARANCE_THRESHOLD = float(os.environ.get("ROBOT_SINGLE_NARROW_CLEARANCE_THRESHOLD", "0.50"))
SINGLE_NARROW_MIN_SEGMENT_LENGTH = float(os.environ.get("ROBOT_SINGLE_NARROW_MIN_SEGMENT_LENGTH", "0.45"))
SINGLE_NARROW_SEGMENT_MERGE_GAP = float(os.environ.get("ROBOT_SINGLE_NARROW_SEGMENT_MERGE_GAP", "0.45"))
SINGLE_NARROW_ENTRY_OFFSET = float(os.environ.get("ROBOT_SINGLE_NARROW_ENTRY_OFFSET", "0.55"))
SINGLE_NARROW_EXIT_OFFSET = float(os.environ.get("ROBOT_SINGLE_NARROW_EXIT_OFFSET", "0.60"))
SINGLE_NARROW_SAMPLE_STEP = float(os.environ.get("ROBOT_SINGLE_NARROW_SAMPLE_STEP", "0.08"))
SINGLE_NARROW_MIN_SUBGOAL_SPACING = float(os.environ.get("ROBOT_SINGLE_NARROW_MIN_SUBGOAL_SPACING", "0.35"))
SINGLE_FINAL_YAW_TOLERANCE = float(os.environ.get("ROBOT_SINGLE_FINAL_YAW_TOLERANCE", "0.12"))
SINGLE_FINAL_REFINE_DISTANCE = float(os.environ.get("ROBOT_SINGLE_FINAL_REFINE_DISTANCE", "0.05"))
SINGLE_FINAL_ACCEPT_DISTANCE = float(os.environ.get("ROBOT_SINGLE_FINAL_ACCEPT_DISTANCE", "0.25"))
SINGLE_FINAL_YAW_ALIGN_DISTANCE = float(os.environ.get("ROBOT_SINGLE_FINAL_YAW_ALIGN_DISTANCE", "0.25"))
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
HOME_DOCK_LASER_CHARGE_CONFIRM_SEC = float(os.environ.get(
    "ROBOT_HOME_DOCK_LASER_CHARGE_CONFIRM_SEC", "1.0"))
GO_HOME_BEHAVIOR_TREE = os.environ.get(
    "ROBOT_GO_HOME_BEHAVIOR_TREE",
    _default_go_home_behavior_tree())
LEAVE_CHARGER_WAIT_SEC = float(os.environ.get("ROBOT_LEAVE_CHARGER_WAIT_SEC", "14.0"))
LEAVE_CHARGER_MAX_ATTEMPTS = int(os.environ.get("ROBOT_LEAVE_CHARGER_MAX_ATTEMPTS", "3"))
LEAVE_CHARGER_STABLE_SEC = float(os.environ.get("ROBOT_LEAVE_CHARGER_STABLE_SEC", "1.0"))
DOCK_CLEARANCE_YAW_TOLERANCE = float(os.environ.get(
    "ROBOT_DOCK_CLEARANCE_YAW_TOLERANCE", "1.10"))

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
            return None
        if time.monotonic() >= deadline:
            return None
        future = client.call_async(Trigger.Request())
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        result = future.result() if future.done() else None
        return result if result and result.success else None

    def start_docking(self, timeout=10.0):
        return bool(self._call(self.start_client, timeout))

    def cancel_docking(self, timeout=3.0):
        return bool(self._call(self.cancel_client, timeout))

    def finish_reverse(self):
        """同一次停车应答同时确认控制器已退出、末次倒车是否走完。"""
        result = self._call(self.cancel_client, 3.0)
        return bool(result), bool(result and result.message == 'REVERSE_COMPLETED')

    def leave_charger(self, timeout=10.0):
        return bool(self._call(self.leave_client, timeout))

def _env_float(name, default):
    try:
        return float(os.environ.get(name, default))
    except (TypeError, ValueError):
        return float(default)


class NavigationServer:
    def __init__(self, host='0.0.0.0', port=2333, debug=False):
        self.localization_backend = 'amcl'
        self._amcl_lock = threading.RLock()
        self._amcl_samples = deque(maxlen=40)
        self._amcl_seq = 0
        self._amcl_last_monotonic = 0.0
        self._amcl_last_covariance = None
        self._amcl_last_pose = None
        self._amcl_nomotion_update_client = None
        self._amcl_nomotion_update_last = 0.0
        self._startup_dock_prior = None
        self._startup_dock_guard_active = False
        self._startup_dock_drift_reported = False
        self._amcl_bootstrap_lock = threading.Lock()
        self._amcl_bootstrap_thread = None
        self._amcl_bootstrap_generation = None
        self._amcl_startup_odom = None
        self._amcl_restart_count = 0
        self._amcl_bootstrap_state = 'idle'
        self._amcl_bootstrap_monitor_started = False
        self._docking_pose_snapshot = None

        self.amcl_startup_xy_std = _env_float(
            'ROBOT_AMCL_STARTUP_XY_STD', 0.02)
        self.amcl_startup_yaw_std = _env_float(
            'ROBOT_AMCL_STARTUP_YAW_STD', 0.03)
        self.amcl_manual_xy_std = _env_float(
            'ROBOT_AMCL_MANUAL_XY_STD', 0.65)
        self.amcl_manual_yaw_std = _env_float(
            'ROBOT_AMCL_MANUAL_YAW_STD', 0.52)
        self.amcl_ready_xy_std_max = _env_float(
            'ROBOT_AMCL_READY_XY_STD_MAX', 0.45)
        self.amcl_ready_yaw_std_max = _env_float(
            'ROBOT_AMCL_READY_YAW_STD_MAX', 0.40)
        self.amcl_runtime_xy_std_max = _env_float(
            'ROBOT_AMCL_RUNTIME_XY_STD_MAX', 0.80)
        self.amcl_runtime_yaw_std_max = _env_float(
            'ROBOT_AMCL_RUNTIME_YAW_STD_MAX', 0.75)
        # 静止时不以位姿消息年龄判失联；缺乏静止证据时仍按软、硬超时验证。
        self.amcl_max_age_sec = _env_float(
            'ROBOT_AMCL_MAX_AGE_SEC', 3.0)
        self.amcl_hard_max_age_sec = _env_float(
            'ROBOT_AMCL_HARD_MAX_AGE_SEC', 15.0)
        self.amcl_refresh_wait_sec = _env_float(
            'ROBOT_AMCL_REFRESH_WAIT_SEC', 3.0)
        self.amcl_refresh_poll_sec = _env_float(
            'ROBOT_AMCL_REFRESH_POLL_SEC', 0.05)
        self.amcl_startup_timeout_sec = _env_float(
            'ROBOT_AMCL_STARTUP_TIMEOUT_SEC', 15.0)
        self.amcl_manual_timeout_sec = _env_float(
            'ROBOT_AMCL_MANUAL_TIMEOUT_SEC', 15.0)
        self.amcl_stable_position_m = _env_float(
            'ROBOT_AMCL_STABLE_POSITION_M', 0.12)
        self.amcl_stable_yaw_rad = _env_float(
            'ROBOT_AMCL_STABLE_YAW_RAD', 0.12)
        self.amcl_post_dock_xy_std = _env_float(
            'ROBOT_AMCL_POST_DOCK_XY_STD', 0.02)
        self.amcl_post_dock_yaw_std = _env_float(
            'ROBOT_AMCL_POST_DOCK_YAW_STD', 0.03)
        self.amcl_post_dock_timeout_sec = _env_float(
            'ROBOT_AMCL_POST_DOCK_TIMEOUT_SEC', 4.0)
        self.amcl_post_dock_max_seed_distance = _env_float(
            'ROBOT_AMCL_POST_DOCK_MAX_SEED_DISTANCE', 0.05)

        logger.info("Navigation build: %s", NAVIGATION_BUILD_ID)
        if not rclpy.ok():
            rclpy.init()
        self.host = host
        self.port = port
        self.debug = debug
        self.state_dir_path = _STATE
        web_dir = os.path.join(get_package_share_directory('robot_server'), 'web')
        self.app = Flask(__name__, static_folder=web_dir, static_url_path='', template_folder=web_dir)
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
        self._tf_log_lock = threading.Lock()
        self._tf_log_previous = None
        self._log_run_id = uuid.uuid4().hex
        self._velocity_samples = {}
        self._latest_foot_state = None
        self._motion_feedback_pending = {}
        self._last_motion_log = 0.0
        self._last_safety_log_state = None
        self._last_safety_log_time = 0.0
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
        # 开机默认在桩上；桩外受控维护可显式关闭此假设，但必须重新定位。
        # 实时充电信号及近桩检查仍独立决定是否必须先离桩。
        self._dock_departure_pending = os.environ.get(
            'ROBOT_STARTUP_AT_DOCK', 'true').strip().lower() != 'false'
        self._odom_lock = threading.Lock()
        self._latest_odom = None
        self._latest_odom_time = 0.0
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
        self.navigator.create_timer(0.1, self._monitor_velocity_owner)
        self.navigator.create_timer(1.0, self._log_active_navigation_tf)
        self.docking_collision_bypass_pub = self.navigator.create_publisher(
            Bool, '/docking_collision_bypass', 10)
        self.depth_status_sub = self.navigator.create_subscription(
            String,
            '/depth_obstacle_filter/status',
            self._depth_status_callback,
            10)
        self.relocalization_status_sub = None
        self.localization_drift_status_sub = None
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
        self.queue_stuck_backup_timeout = max(
            1.0, min(30.0, QUEUE_STUCK_BACKUP_TIMEOUT))
        self.queue_stuck_backup_rear_x = min(-0.05, QUEUE_STUCK_BACKUP_REAR_X)
        self.queue_stuck_backup_footprint_padding = max(
            0.0, min(0.15, QUEUE_STUCK_BACKUP_FOOTPRINT_PADDING))
        self.queue_stuck_backup_safety_margin = max(
            0.0, min(0.10, QUEUE_STUCK_BACKUP_SAFETY_MARGIN))
        self.queue_stuck_backup_sensor_max_age = max(
            0.10, min(1.0, QUEUE_STUCK_BACKUP_SENSOR_MAX_AGE))
        self.queue_stuck_backup_precheck_samples = max(
            1, min(5, QUEUE_STUCK_BACKUP_PRECHECK_SAMPLES))
        self.queue_stuck_scan_max_age = max(0.05, QUEUE_STUCK_SCAN_MAX_AGE)
        self.queue_stuck_laser_offset_x = QUEUE_STUCK_LASER_OFFSET_X
        self.queue_stuck_laser_offset_y = QUEUE_STUCK_LASER_OFFSET_Y
        self.queue_stuck_laser_cos_yaw = math.cos(QUEUE_STUCK_LASER_YAW)
        self.queue_stuck_laser_sin_yaw = math.sin(QUEUE_STUCK_LASER_YAW)
        self.queue_stuck_laser_flip_y = QUEUE_STUCK_LASER_FLIP_Y
        self.queue_obstacle_replan_distance = max(0.8, QUEUE_OBSTACLE_REPLAN_DISTANCE)
        self.queue_obstacle_emergency_distance = max(0.25, min(
            self.queue_obstacle_replan_distance, QUEUE_OBSTACLE_EMERGENCY_DISTANCE))
        self.queue_obstacle_front_half_width = max(0.10, QUEUE_OBSTACLE_FRONT_HALF_WIDTH)
        self.queue_obstacle_clear_samples = max(1, QUEUE_OBSTACLE_CLEAR_SAMPLES)
        self.queue_continue_on_segment_failure = QUEUE_CONTINUE_ON_SEGMENT_FAILURE
        self.queue_max_consecutive_failures = max(1, QUEUE_MAX_CONSECUTIVE_FAILURES)
        self.queue_doorway_diag_enabled = QUEUE_DOORWAY_DIAG_ENABLED
        self.queue_diag_half_width = max(0.0, QUEUE_DIAG_HALF_WIDTH)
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
        self._pose_trust_revoked = False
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
        self._navigation_event('service_started', startup_at_dock=self._dock_departure_pending,
                               recording_enabled=self._bag_recorder.config.enabled)

        self.amcl_pose_sub = self.navigator.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self._amcl_pose_callback,
            20)
        self._localization_active_client = self.navigator.create_client(
            Trigger, '/lifecycle_manager_localization/is_active')
        self._amcl_nomotion_update_client = self.navigator.create_client(
            Empty, '/request_nomotion_update')

        # V2 运动恢复统一由任务管理器执行，点位失败策略沿用现有配置。
        self.queue_segment_anchor_enabled = False
        self.queue_odom_map_fusion_enabled = False
        self.post_goal_self_localization_enabled = False
        self.require_depth_obstacles = False

        logger.info(
            'Navigation v2 build: %s; localization=AMCL; '
            'Cartographer=mapping-only; depth=shadow; recovery=task-manager-layered',
            NAVIGATION_BUILD_ID)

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
        self._schedule_amcl_bootstrap(generation)
        if not self._amcl_bootstrap_monitor_started:
            self._amcl_bootstrap_monitor_started = True
            threading.Thread(
                target=self._amcl_bootstrap_recovery_loop,
                name='AmclDockBootstrapRecovery',
                daemon=True).start()


    def _current_localization_generation(self):
        with self._localization_generation_lock:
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
            self._pose_trust_revoked = True
            self._last_localization_failure_reason = str(reason)
        logger.warning("Pose marked untrusted: %s", reason)
        return True

    def _pose_navigation_locked(self):
        """定位被明确撤销后，协方差变小也不能恢复导航准入。"""
        return bool(self._pose_trust_revoked or self._manual_relocalization_required)

    def _mark_pose_trusted(self, reason):
        with self._localization_generation_lock:
            self._pose_trusted.set()
            self._pose_restore_done.set()
            self._pose_trust_revoked = False
            self._last_localization_failure_reason = None
        self._set_manual_relocalization_required(False, reason)
        logger.info("Pose trusted for navigation: %s", reason)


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


    def _get_localization_status(self):
        process_state = 'UNKNOWN'
        if self.navigation_manager is not None:
            try:
                process_state = str(
                    self.navigation_manager.get_slam_state().get('state', 'UNKNOWN'))
            except Exception:
                pass
        mapping_active = process_state == 'MAPPING'
        mapping_transition = process_state.startswith('MAPPING')
        sample = self._amcl_snapshot()
        mode = self._localization_mode
        if mapping_active:
            mode = 'mapping'
        elif mapping_transition:
            mode = process_state.lower()
        status = {
            'backend': 'amcl',
            'mode': mode,
            'config': 'amcl_params.yaml',
            'switching': self._localization_switching.is_set(),
            'navigation_ready': (
                False if mapping_transition or self._pose_navigation_locked()
                else self._navigation_localization_ready.is_set()),
            'pose_trusted': (
                self._pose_trusted.is_set() and not self._pose_navigation_locked()),
            'process_state': process_state,
            'startup_state': self._amcl_bootstrap_state,
            'startup_restarts': self._amcl_restart_count,
        }
        executor_ok, executor_reason = self._executor_health()
        status['executor_healthy'] = executor_ok
        if not executor_ok:
            status['executor_error'] = executor_reason
            status['navigation_ready'] = False
            status['pose_trusted'] = False
        drift = self._startup_dock_drift(sample)
        if drift is not None:
            status['navigation_ready'] = False
            status['pose_trusted'] = False
            status['dock_drift_m'] = round(drift, 3)
        if sample:
            status['amcl'] = {
                'age_sec': round(sample['age_sec'], 3),
                'std_x': round(sample['std_x'], 4),
                'std_y': round(sample['std_y'], 4),
                'std_yaw': round(sample['std_yaw'], 4),
                'pose': {
                    'x': sample['x'], 'y': sample['y'], 'theta': sample['yaw']},
            }
        return status



    def _wait_localization_startup(self, generation):
        """地图到达不代表 AMCL 已激活，使用现有执行器异步确认整组状态。"""
        client = self._localization_active_client
        deadline = time.monotonic() + self.amcl_startup_timeout_sec
        pending = None
        probe_at = 0.0
        try:
            while time.monotonic() < deadline:
                if (generation != self._current_localization_generation()
                        or self._shutdown_requested.is_set() or self._executor_failed.is_set()):
                    return False
                if self._amcl_startup_odom is None:
                    self._amcl_startup_odom = self._get_latest_odom_pose(max_age=1.0)
                with self._static_map_lock:
                    mapped = (self._static_map_received and
                              self._static_map_received_generation == generation)
                try:
                    if pending is not None and pending.done():
                        response = pending.result()
                        pending = None
                        if response.success and mapped:
                            return True
                    if mapped and time.monotonic() >= probe_at and client.service_is_ready():
                        probe_at = time.monotonic() + 1.0
                        if pending is not None:
                            pending.cancel()
                        pending = client.call_async(Trigger.Request())
                except RuntimeError as error:
                    pending = None
                    logger.warning('定位生命周期查询失败，将在启动期限内重试: %s', error)
                self._shutdown_requested.wait(0.1)
            return False
        finally:
            if pending is not None and not pending.done():
                pending.cancel()

    def _ensure_startup_localization(self, generation):
        while True:
            try:
                ready = self._wait_localization_startup(generation)
            except Exception:
                logger.exception('查询定位生命周期失败')
                if generation != self._current_localization_generation():
                    return False
                self._amcl_bootstrap_state = 'lifecycle_failed'
                self._mark_pose_untrusted('定位生命周期查询异常', generation)
                return False
            with self._relocalization_transaction_lock:
                if (generation != self._current_localization_generation()
                        or self._shutdown_requested.is_set()):
                    return False
                healthy, reason = self._executor_health()
                if not healthy:
                    self._amcl_bootstrap_state = 'executor_failed'
                    self._mark_pose_untrusted(reason, generation)
                    return False
                if (not self._startup_dock_prior_still_safe()
                        or self._manual_relocalization_required
                        or self._get_motion_snapshot()['motion_action_active']
                        or ((not ready or self._amcl_restart_count)
                            and not self._amcl_stationary_since_sample(
                                {'odom_pose': self._amcl_startup_odom}))):
                    self._amcl_bootstrap_state = 'manual_pose_required'
                    self._mark_pose_untrusted('定位启动期间无法确认桩位仍安全', generation)
                    return False
                if ready:
                    return True
                with self._static_map_lock:
                    mapped = self._static_map_received_generation == generation
                reason = '定位生命周期未激活' if mapped else '静态地图等待超时'
                self._mark_pose_untrusted(reason, generation)
                if self._amcl_restart_count >= 2:
                    self._amcl_bootstrap_state = 'lifecycle_failed' if mapped else 'waiting_map'
                    logger.error('定位启动重试耗尽 generation=%s reason=%s', generation, reason)
                    return False
                self._amcl_restart_count += 1
                self._amcl_bootstrap_state = 'restarting_localization'
                logger.warning('定位启动恢复 generation=%s attempt=%s/2 reason=%s',
                               generation, self._amcl_restart_count, reason)
                with self._static_map_lock:
                    self._static_map_received = False
                    self._static_map_received_generation = None
                try:
                    if self.navigation_manager.restart_localization():
                        self._amcl_bootstrap_state = 'running'
                        continue
                except OSError:
                    logger.exception('定位进程组重启失败')
                self._amcl_bootstrap_state = 'lifecycle_failed'
                self._mark_pose_untrusted('无法安全重启定位进程组', generation)
                return False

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
        """Initialize AMCL from the calibrated dock prior.

        The physical invariant (power-on at charger) is the prior. AMCL is
        allowed to correct that prior inside a local uncertainty cloud; no
        Cartographer trajectory is created or restarted.
        """
        if generation is None:
            generation = self._current_localization_generation()
        if generation != self._current_localization_generation():
            return False
        if not self._startup_dock_prior_still_safe():
            self._amcl_bootstrap_state = 'manual_pose_required'
            self._mark_pose_untrusted(
                'AMCL startup dock prior is no longer safe after robot movement',
                generation)
            return False

        self._amcl_bootstrap_state = 'running'
        self._navigation_localization_ready.clear()
        self._pose_restore_done.clear()
        self._localization_switching.set()
        self._set_localization_mode(
            'amcl_startup_initializing', 'amcl_params.yaml', generation)
        try:
            if not self._ensure_startup_localization(generation):
                return False

            pose = self._resolve_startup_pose()
            if not pose:
                self._amcl_bootstrap_state = 'missing_dock_prior'
                self._mark_pose_untrusted(
                    'AMCL startup requires dock/tag_0 prior', generation)
                return False
            expected = (
                float(pose['x']), float(pose['y']),
                self._normalize_angle(float(pose['theta'])))
            self._startup_dock_prior = expected
            self._startup_dock_guard_active = True
            self._startup_dock_drift_reported = False
            ok, reason, start_seq = self._publish_amcl_prior(
                expected[0], expected[1], expected[2],
                self.amcl_startup_xy_std, self.amcl_startup_yaw_std)
            if not ok:
                self._amcl_bootstrap_state = (
                    'waiting_initialpose'
                    if 'subscriber unavailable' in reason else 'failed')
                self._mark_pose_untrusted(reason, generation)
                return False

            converged = self._wait_amcl_convergence(
                start_seq,
                self.amcl_startup_timeout_sec,
                expected_pose=expected,
                max_seed_distance=0.05,
                max_seed_yaw=0.08)
            if converged is None:
                self._amcl_bootstrap_state = 'convergence_failed'
                self._mark_pose_untrusted(
                    'AMCL did not converge from dock prior', generation)
                return False
            if generation != self._current_localization_generation():
                return False

            self._set_localization_mode(
                'amcl_localization', 'amcl_params.yaml', generation)
            self._mark_pose_trusted(
                'AMCL converged from fixed-dock startup prior')
            self._manual_relocalization_required = False
            self._navigation_localization_ready.set()
            self._amcl_bootstrap_state = 'ready'
            logger.info(
                'AMCL startup READY: pose=(%.3f, %.3f, %.3f), '
                'dock prior=(%.3f, %.3f, %.3f)',
                converged[0], converged[1], converged[2],
                expected[0], expected[1], expected[2])
            return True
        finally:
            if generation == self._current_localization_generation():
                self._localization_switching.clear()
                self._pose_restore_done.set()

    def _start_pose_restore_for_generation(self, generation):
        return self._schedule_amcl_bootstrap(generation)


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
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        diagnostic_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.navigator.create_subscription(
            String, '/navigation/motion_safety', self._motion_safety_callback, 10)
        self.navigator.create_subscription(Twist, '/cmd_vel', self._cmd_vel_callback, 10)
        for topic in ('/cmd_vel_controller', '/cmd_vel_recovery', '/cmd_vel_alignment',
                      '/cmd_vel_nav', '/cmd_vel_pre_collision', '/cmd_vel_collision'):
            self.navigator.create_subscription(
                Twist, topic, lambda msg, name=topic: self._velocity_sample_callback(name, msg), diagnostic_qos)
        self.navigator.create_subscription(String, '/alarm_state', self._alarm_state_callback, 10)
        self.navigator.create_subscription(
            String, '/localization_drift_diagnostics',
            self._localization_drift_callback, 10)
        wheel_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.navigator.create_subscription(
            Odometry, '/odom', self._odom_callback, wheel_qos)
        self.navigator.create_subscription(
            Odometry, '/wheel_odom', self._wheel_odom_callback, wheel_qos)
        self.navigator.create_subscription(
            FootSideState, '/foot_state', self._foot_state_callback, diagnostic_qos)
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
            now = time.monotonic()
            state = (payload['blocked'], payload['reason'],
                     (payload.get('check') or {}).get('code'))
            if (state != getattr(self, '_last_safety_log_state', None) or
                    now - getattr(self, '_last_safety_log_time', 0.0) >= 30.0):
                self._last_safety_log_state, self._last_safety_log_time = state, now
                self._navigation_event('motion_safety', safety=payload,
                                       motion=self._motion_log_snapshot())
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
        self._velocity_sample_callback('/cmd_vel', msg)
        linear = float(msg.linear.x)
        angular = float(msg.angular.z)
        if abs(linear) < 0.003 and abs(angular) < 0.01:
            return
        with self._motion_lock:
            self._last_cmd_vel_time = time.time()
            self._last_cmd_vel = (linear, angular)

    def _velocity_sample_callback(self, topic, msg):
        now = time.monotonic()
        with self._motion_lock:
            if not hasattr(self, '_velocity_samples'):
                self._velocity_samples = {}
            self._velocity_samples[topic] = (now, float(msg.linear.x), float(msg.angular.z))
        if topic == '/cmd_vel':
            self._log_motion_feedback_mismatch(now, float(msg.linear.x), float(msg.angular.z))
        manager = getattr(self, 'task_manager', None)
        if topic == '/cmd_vel' and manager is not None and manager.active.is_set():
            manager.check_wheel_feedback((float(msg.linear.x), float(msg.angular.z)))
            if now - getattr(self, '_last_motion_log', 0.0) >= 2.0:
                self._last_motion_log = now
                self._navigation_event('motion_sample', motion=self._motion_log_snapshot())

    def _log_motion_feedback_mismatch(self, now, linear, angular):
        """仅记录最终输出与新鲜里程计的持续偏差，不介入运动控制。"""
        with self._odom_lock:
            odom = self._latest_odom
            age = now - self._latest_odom_time
            measured = ((float(odom.twist.twist.linear.x), float(odom.twist.twist.angular.z))
                        if odom is not None else None)
        warnings = []
        with self._motion_lock:
            pending = self._motion_feedback_pending
            if measured is None or not 0.0 <= age <= 0.5:
                pending.clear()
                return
            # 日志默认门槛：连续2秒，命令间隔不超过0.5秒，同分量每10秒重复。
            for axis, name, output, actual, output_min, zero_max, unit in (
                    ('vx', '线速度', linear, measured[0], 0.01, 0.003, 'm/s'),
                    ('wz', '角速度', angular, measured[1], 0.03, 0.01, 'rad/s')):
                if not math.isfinite(output) or not math.isfinite(actual):
                    pending.pop(axis, None)
                    continue
                moving_without_command = abs(output) <= zero_max and abs(actual) >= (
                    0.02 if axis == 'vx' else 0.05)
                stalled = abs(output) >= output_min and abs(actual) <= zero_max
                if not (moving_without_command or stalled):
                    pending.pop(axis, None)
                    continue
                kind = 'uncommanded_motion' if moving_without_command else 'no_response'
                state = pending.get(axis)
                if state is None or state['kind'] != kind or now - state['last_sample'] > 0.5:
                    state = pending[axis] = {'since': now, 'last_logged': -math.inf, 'kind': kind}
                state['last_sample'] = now
                duration = now - state['since']
                if duration < 2.0 or now - state['last_logged'] < 10.0:
                    continue
                state['last_logged'] = now
                description = (f'{name}输出接近0但里程计仍有反馈' if moving_without_command
                               else f'有{name}输出但里程计实测接近0')
                warnings.append({
                    'kind': kind, 'axis': axis, 'command_topic': '/cmd_vel', 'feedback_topic': '/odom',
                    'output_velocity': output, 'measured_velocity': actual, 'unit': unit,
                    'duration_sec': duration, 'odom_age_sec': age, 'sampled_at': time.time(),
                    'summary': (f'{description}：'
                                f'输出={output:.4f}{unit}，实测={actual:.4f}{unit}，'
                                f'持续={duration:.1f}s，反馈年龄={age:.3f}s；'
                                '底盘执行或反馈异常原因待核实'),
                })
        if not warnings:
            return
        foot_state, foot_summary = self._foot_state_evidence(now)
        for warning in warnings:
            warning['foot_state'] = foot_state
            warning['summary'] += '；' + foot_summary
            manager = getattr(self, 'task_manager', None)
            if manager is not None:
                manager.record_motion_feedback_warning(warning)
            self._navigation_event('motion_feedback_mismatch', **warning)

    def _foot_state_callback(self, msg):
        received = time.monotonic()
        stamp = msg.header.stamp
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        stamp_age = (self.navigator.get_clock().now().nanoseconds - stamp_ns) / 1e9
        with self._motion_lock:
            self._latest_foot_state = received, stamp_ns, stamp_age, msg

    def _foot_state_snapshot(self, now):
        """停稳检查与诊断共用同一帧和时间有效性规则。"""
        with self._motion_lock:
            sample = self._latest_foot_state
        if sample is None:
            return {'status': 'unavailable'}
        received, stamp_ns, stamp_age, msg = sample
        # 读取前可能恰有新帧到达，以拿到快照的时间为准。
        age = (time.monotonic() if received > now else now) - received
        source_age = stamp_age + age
        evidence = {'stamp_ns': stamp_ns, 'age_sec': round(age, 3),
                    'source_age_sec': round(source_age, 3)}
        if not (0.0 <= age <= 0.5 and stamp_ns > 0 and -0.05 <= source_age <= 0.5):
            return {**evidence, 'status': 'stale'}
        wheels = {joint.name: {
            'speed_rpm': joint.speed, 'position_mm': joint.pos, 'servo_state': joint.servo_state,
            'run_state': joint.run_state, 'error_code': joint.error_code}
            for joint in msg.joints if joint.name in {'left_wheel', 'right_wheel'}}
        status = 'fresh' if len(msg.joints) == len(wheels) == 2 else 'incomplete'
        return {**evidence, 'status': status, 'wheels': wheels}

    def _foot_state_evidence(self, now):
        evidence = self._foot_state_snapshot(now)
        if evidence['status'] == 'unavailable':
            return evidence, '/foot_state 暂无数据'
        if evidence['status'] == 'stale':
            return evidence, '/foot_state 数据时间无效或已过期'
        wheels = evidence['wheels']
        details = [
            f'{label}轮速={wheel["speed_rpm"]}rpm、位置={wheel["position_mm"]}mm、'
            f'伺服={wheel["servo_state"]}、运行={wheel["run_state"]}、错误码={wheel["error_code"]}'
            if wheel is not None else f'{label}缺失'
            for label, wheel in (('左轮', wheels.get('left_wheel')),
                                 ('右轮', wheels.get('right_wheel')))]
        return evidence, '/foot_state ' + '，'.join(details)

    def _motion_log_snapshot(self):
        now = time.monotonic()
        with self._motion_lock:
            chain = {name: {'age_sec': round(now - item[0], 3),
                            'vx': item[1], 'wz': item[2]}
                     for name, item in getattr(self, '_velocity_samples', {}).items()}
        with self._odom_lock:
            odom = self._latest_odom
            odom_age = now - self._latest_odom_time if odom is not None else None
            if odom is not None:
                p, q, v = odom.pose.pose.position, odom.pose.pose.orientation, odom.twist.twist
                measured = {'x': p.x, 'y': p.y,
                            'yaw': math.atan2(2 * (q.w * q.z + q.x * q.y),
                                              1 - 2 * (q.y * q.y + q.z * q.z)),
                            'vx': v.linear.x, 'wz': v.angular.z}
            else:
                measured = None
        return {'velocity_chain': chain, 'odom_age_sec': odom_age, 'odom': measured,
                'alarm_state': self._alarm_snapshot(now),
                'map_pose': getattr(self, '_amcl_last_pose', None)}

    def _navigation_event(self, event, **fields):
        manager = getattr(self, 'task_manager', None)
        context = manager.get_task_result() if manager is not None else {}
        context = {key: (context or {}).get(key) for key in (
            'task_id', 'attempt_id', 'task_kind', 'task_point_index', 'task_point_name')}
        if manager is not None:
            action = manager.__dict__.get('_logged_motion') or {}
            context.update(log_task_id=manager.__dict__.get('_log_task_id'),
                           action_id=action.get('action_id') or manager.__dict__.get('_log_nav2_action_id'),
                           task_active=manager.active.is_set())
        tf_checkpoints = {
            'task_started': '任务开始', 'task_finished': '任务结束',
            'nav2_action_dispatch': '下发导航', 'navigation_stall': '导航停滞',
            'navigation_failure': '导航失败', 'motion_started': '动作开始',
            'motion_finished': '动作结束', 'navigation_tf_sample': '任务采样',
            'docking_localization_restore_before': '回桩位姿恢复前',
            'docking_localization_restore_after': '回桩位姿恢复后',
        }
        if context.get('log_task_id') and event in tf_checkpoints:
            tf, summary = self._log_tf_snapshot(context['log_task_id'])
            fields['tf'] = tf
            if event != 'navigation_tf_sample' or tf.get('changes', {}).get(
                    'map_to_odom', {}).get('status') == 'jump':
                label = fields.get('label') or tf_checkpoints[event]
                tf_summary = f'TF（{label}）{summary}'
                fields['summary'] = '；'.join(filter(None, (fields.get('summary'), tf_summary)))
        emit_event(logger, event, dict(context, build_id=NAVIGATION_BUILD_ID,
                   run_id=getattr(self, '_log_run_id', None)), **fields)

    def _log_active_navigation_tf(self):
        manager = getattr(self, 'task_manager', None)
        if manager is not None and manager.active.is_set():
            self._navigation_event('navigation_tf_sample')

    def _log_tf_snapshot(self, log_task_id):
        with self._tf_log_lock:
            try:
                sample = self._read_tf_snapshot()
            except TransformException as error:
                return {'status': 'unavailable', 'detail': str(error)}, '两段 TF 暂无同时间戳数据'
            if sample is None:
                return {'status': 'unavailable'}, '两段 TF 暂无有效的新鲜采样'
            previous_task, previous = self._tf_log_previous or (None, None)
            if previous_task != log_task_id or sample['stamp_ns'] < previous['stamp_ns']:
                self._tf_log_previous = (log_task_id, sample)
                return dict(sample, status='baseline'), '已记录两段 TF 基线'
            if sample['stamp_ns'] == previous['stamp_ns']:
                return dict(sample, status='same_stamp'), '沿用上一条 TF 采样'
            changes, summary = tf_change(previous, sample)
            self._tf_log_previous = (log_task_id, sample)
            return dict(sample, status='compared', changes=changes,
                        previous_stamp_ns=previous['stamp_ns']), summary

    def _read_tf_snapshot(self):
        frames = (('map', 'odom'), ('odom', 'base_link'))
        buffer = self.navigator.tf_buffer
        latest = [buffer.lookup_transform(parent, child, rclpy.time.Time())
                  for parent, child in frames]
        stamp = min(rclpy.time.Time.from_msg(tf.header.stamp) for tf in latest)
        age_ns = self.navigator.get_clock().now().nanoseconds - stamp.nanoseconds
        if stamp.nanoseconds == 0 or not 0 <= age_ns <= 500_000_000:
            return None
        sample = {'stamp_ns': stamp.nanoseconds}
        for parent, child in frames:
            transform = buffer.lookup_transform(parent, child, stamp).transform
            pose = (transform.translation.x, transform.translation.y,
                    self._yaw_from_quaternion(transform.rotation))
            if not all(math.isfinite(value) for value in pose):
                return None
            sample[f'{parent}_to_{child}'] = pose
        return sample

    def _odom_callback(self, msg):
        with self._odom_lock:
            self._latest_odom = msg
            self._latest_odom_time = time.monotonic()

    def _alarm_snapshot(self, now):
        # 组合消息接收时间不代表单个硬件寄存器的更新时间。
        received, values = getattr(self, '_alarm_observation', (None, {}))
        return {'message_age_sec': None if received is None else round(now - received, 3),
                'values': values,
                'unknown': [key for key in ('urgent_stop', 'front_collision', 'back_collision')
                            if values.get(key) not in (0, 1)]}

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
        values = {key: data.get(key, {}).get('value') for key in (
            'urgent_stop', 'front_collision', 'back_collision', 'charge_state')}
        previous_values = getattr(self, '_alarm_observation', (None, None))[1]
        self._alarm_observation = (time.monotonic(), values)
        if values != previous_values:
            self._navigation_event('hardware_state_changed', source='/alarm_state',
                                   previous=previous_values, current=values)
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
            previous = (self._charge_signal_active, self._dock_departure_pending)
            self._charge_signal_active = (raw_value == 0)
            self._charge_signal_time = time.monotonic()
            if raw_value == 0:
                self._dock_departure_pending = True
                if not was_active:
                    self._charge_contact_edge_time = self._charge_signal_time
            current = (self._charge_signal_active, self._dock_departure_pending)
        if previous != current:
            self._navigation_event(
                'charge_state_changed', source='/alarm_state', raw_value=raw_value,
                previous={'charge_signal_active': previous[0], 'dock_departure_pending': previous[1]},
                current={'charge_signal_active': current[0], 'dock_departure_pending': current[1]},
                source_stamp=None,
                motion=self._motion_log_snapshot())
        self._bag_recorder.charge(raw_value == 0)

    def _localization_drift_callback(self, msg):
        try:
            data = json.loads(msg.data)
        except (TypeError, ValueError, json.JSONDecodeError):
            return
        with self._localization_drift_lock:
            self._latest_localization_drift = data
            self._latest_localization_drift_time = time.monotonic()


    def _check_navigation_pose_health(self, require_good=False):
        healthy, reason = self._amcl_runtime_health(
            require_converged=False, refresh_stale=True)
        return self._nav2_pipeline_health() if healthy else (False, reason)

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
        self._navigation_event('recording_status', path=path,
                               enabled=self._bag_recorder.config.enabled,
                               error=self._bag_recorder.last_error)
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

    def _monitor_velocity_owner(self):
        # 即使轮速和速度话题同时静默，也每 100 ms 检查一次并及时撤销授权。
        manager = getattr(self, 'task_manager', None)
        if manager is not None and manager.active.is_set():
            manager.check_wheel_feedback()
        self._publish_velocity_owner()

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
        if manager is not None and manager._cancel_requested.is_set():
            owner = 'idle'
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
            "foot_state": self._foot_state_snapshot(time.monotonic()),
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
            previous = self._current_state
            self._current_state = state
        if previous != state:
            self._navigation_event('robot_state_changed', previous=previous.value, current=state.value,
                                   source=threading.current_thread().name)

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

    def _validate_dock_departure_pose(self):
        """真实充电触点有效时，先核对桩位再离桩，避免带着漂移起点规划。"""
        if self._is_charge_signal_active(max_age=2.0):
            expected = self._resolve_startup_pose()
            sample = self._amcl_snapshot()
            if not expected:
                self._mark_pose_untrusted('Confirmed charging dock pose is unavailable before departure')
                return False
            distance = (math.hypot(sample['x'] - expected['x'], sample['y'] - expected['y'])
                        if sample is not None else math.inf)
            angle = (abs(self._normalize_angle(sample['yaw'] - expected.get('theta', 0.0)))
                     if sample is not None else math.inf)
            if distance > self.amcl_post_dock_max_seed_distance or angle > 0.08:
                logger.warning('离桩前充电桩位不一致: distance=%.3f yaw=%.3f，重新收敛后再离桩',
                               distance, angle)
                if not self._on_docking_charge_confirmed():
                    return False
                self._release_startup_dock_guard()
        return True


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


    def _try_recover_startup_localization_ready(self, context):
        executor_ok, reason = self._executor_health()
        if not executor_ok:
            self._mark_pose_untrusted(reason)
            return False
        if self._pose_navigation_locked():
            return False
        if self._navigation_localization_ready.is_set():
            return self._pose_trusted.is_set()
        ok, reason = self._amcl_runtime_health(
            require_converged=True, refresh_stale=True)
        if ok:
            generation = self._current_localization_generation()
            self._set_localization_mode(
                'amcl_localization', 'amcl_params.yaml', generation)
            self._mark_pose_trusted(f'{context}: AMCL localization healthy')
            self._navigation_localization_ready.set()
            return True
        logger.debug('%s: AMCL not ready: %s', context, reason)
        return False

    def _enforce_pose_health_or_lock(self, context):
        if self._localization_switching.is_set():
            return False
        if self._pose_navigation_locked():
            return False
        if (not self._navigation_localization_ready.is_set()
                or not self._pose_trusted.is_set()):
            if not self._try_recover_startup_localization_ready(context):
                return False
        ok, reason = self._amcl_runtime_health(
            require_converged=False, refresh_stale=True)
        if not ok:
            self._mark_pose_untrusted(f'{context}: {reason}')
            return False
        return self._pose_trusted.is_set() and not self._pose_navigation_locked()

    def _relocalization_diagnostic_snapshot(self):
        sample = self._amcl_snapshot()
        if not sample:
            return {'source': 'amcl', 'matched': None, 'accepted': None}
        return {
            'source': 'amcl',
            'matched': True,
            'accepted': self._navigation_localization_ready.is_set(),
            'reason': 'amcl_covariance',
            'score': None,
            'origin_score': None,
            'correction_distance': None,
            'correction_yaw': None,
            'std_x': sample['std_x'],
            'std_y': sample['std_y'],
            'std_yaw': sample['std_yaw'],
        }


    def _localization_failure_payload(self, context):
        localization = self._get_localization_status()
        process_state = str(localization.get('process_state', ''))
        executor_ok, executor_reason = self._executor_health()
        retryable = True
        error = 'Robot localization is not ready'
        if not executor_ok:
            code = 'ros_executor_failed'
            message = 'The ROS executor is unavailable.'
            reason = executor_reason
        elif process_state.startswith('MAPPING'):
            code = 'mapping_active'
            message = 'Navigation is unavailable while Cartographer mapping is active.'
            reason = f'mapping mode owns the lidar/map pipeline ({process_state})'
        elif self._localization_switching.is_set():
            code = 'relocalization_pending'
            message = 'AMCL is applying an initial-pose prior.'
            reason = 'AMCL localization transition in progress'
        elif self._pose_navigation_locked():
            code = 'localization_not_trusted'
            message = 'Navigation is refused because localization is not trusted.'
            reason = (
                self._last_localization_failure_reason
                or 'Localization is not trusted')
            error = reason
            retryable = False
        else:
            ok, health_reason = self._amcl_runtime_health(require_converged=True)
            code = 'startup_localization_pending' if not self._pose_restore_done.is_set() else 'localization_not_ready'
            message = 'AMCL localization is not ready for navigation.'
            reason = health_reason if not ok else 'AMCL readiness has not been committed'
        return {
            'accepted': False,
            'retryable': retryable,
            'error': error,
            'error_code': code,
            'message': message,
            'reason': reason,
            'context': context,
            'localization': localization,
            'relocalization': self._relocalization_diagnostic_snapshot(),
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








    def _apply_scan_validated_post_goal_pose(self, target_pose, context):
        logger.info(
            "%s skipped: post-goal Cartographer trajectory re-seeding is "
            "disabled", context)
        return None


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
        sample = self._odom_sample(max_age)
        return sample[0] if sample else None

    def _odom_sample(self, max_age):
        # 位姿、速度、源时间取自同一帧，避免重复读旧帧时误判停稳。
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
        pose = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y),
                self._yaw_from_odom(msg))
        velocity = msg.twist.twist
        twist = (velocity.linear.x, velocity.linear.y, velocity.angular.z)
        stamp = msg.header.stamp
        return pose, twist, stamp.sec * 1_000_000_000 + stamp.nanosec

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


    def _maybe_correct_map_pose_from_wheel_odom(self, context, baseline):
        logger.debug(
            "%s: odom/map Cartographer trajectory re-seeding is disabled",
            context)
        return True


    @staticmethod
    def _is_home_tag(tag):
        if tag is None:
            return False
        normalized = str(tag).strip().lower().replace("-", "_")
        return normalized in {"tag0", "tag_0"}




    def _segment_heading(self, x1, y1, x2, y2, fallback_theta):
        if self._distance_xy(x1, y1, x2, y2) < self.queue_heading_min_segment:
            return fallback_theta
        return math.atan2(y2 - y1, x2 - x1)





    def _log_request(self):
        if request.method == 'POST':
            data = request.get_json(silent=True)
            logger.info(f"[POST] {request.path} Body: {data}")

    def _setup_routes(self):
        self.app.before_request(self._log_request)
        self.app.add_url_rule('/', view_func=self._handle_web_console)
        self.app.add_url_rule('/index.html', view_func=self._handle_web_console)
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

    def _handle_web_console(self):
        return render_template('index.html', rosbridge_port=os.getenv('ROBOT_ROSBRIDGE_PORT', '9091'))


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
        if self.navigation_manager is not None:
            try:
                process_state = str(
                    self.navigation_manager.get_slam_state().get('state', ''))
            except Exception:
                process_state = ''
            if process_state.startswith('MAPPING'):
                return jsonify({
                    'accepted': False,
                    'error_code': 'MAPPING_ACTIVE',
                    'retryable': True,
                    'message': (
                        'Manual localization is unavailable while Cartographer '
                        'mapping is active or changing state.'),
                    'process_state': process_state,
                }), 409

        data = request.get_json() or {}
        pose = data.get('pose')
        if not pose:
            return jsonify({'error': 'No pose'}), 400

        task_manager = getattr(self, 'task_manager', None)
        task_active = bool(task_manager and task_manager.active.is_set())
        state = self._get_state()
        if task_active or state in (
                RobotState.NAVIGATING, RobotState.CANCELLING,
                RobotState.DOCKING, RobotState.LEAVING_CHARGER):
            return jsonify({
                'accepted': False,
                'error_code': 'ROBOT_TASK_ACTIVE',
                'retryable': True,
                'message': 'Stop the active robot task before relocalization.',
            }), 409
        if self._localization_switching.is_set():
            return jsonify({
                'accepted': False,
                'error_code': 'LOCALIZATION_BUSY',
                'retryable': True,
                'message': 'Localization is already changing state.',
            }), 409

        try:
            x = float(pose['x'])
            y = float(pose['y'])
            theta = self._normalize_angle(float(pose.get('theta', 0.0)))
        except (KeyError, TypeError, ValueError):
            return jsonify({'error': 'Invalid pose'}), 400

        previous_pose = None
        if self._navigation_localization_ready.is_set():
            try:
                candidate = tuple(float(v) for v in self.navigator.getCurrentPose())
                if all(math.isfinite(v) for v in candidate):
                    previous_pose = candidate
            except Exception:
                previous_pose = None

        generation = self._begin_localization_transition(
            'manual_initial_pose_pending', 'amcl_params.yaml')
        threading.Thread(
            target=self._apply_manual_amcl_initial_pose,
            args=(x, y, theta, generation, previous_pose),
            name='ManualAmclRelocalization',
            daemon=True).start()
        return jsonify({
            'status': 'pending',
            'switch_pending': True,
            'backend': 'amcl',
        }), 200

    def _handle_get_nav_state(self):

        motion = self._get_motion_snapshot()
        state = self._resolve_operational_state(motion)
        docking_status = self.docking_client.get_status() if self.docking_client else None
        internal_state = self._get_internal_state_value()
        nav_task_active = self._nav_task_active.is_set()
        navigation_status = self._get_navigation_status_snapshot()
        is_busy = nav_task_active or state not in (
            RobotState.IDLE, RobotState.CHARGING)
        with self._charge_signal_lock:
            charge_signal_age = (max(0.0, time.monotonic() - self._charge_signal_time)
                                 if self._charge_signal_active is not None else None)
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
            'charge_signal_age_sec': charge_signal_age,
            'dock_departure_pending': self._dock_departure_pending,
            'motion': motion,
            'localization': self._get_localization_client_status(),
            'localization_drift': self._localization_drift_status_snapshot(),
            'last_queue_summary': self.task_manager._get_last_queue_summary(),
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
        if not isinstance(pose, dict):
            return jsonify({'accepted': False, 'error': 'Invalid pose'}), 400
        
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
            start.pose.orientation.w = 1.0
            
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
                path = self.navigator.getPath(start, goal, planner_id='GridBased', use_start=True)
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


    @staticmethod
    def _yaw_from_quaternion(q):
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))


    def _amcl_pose_callback(self, msg):
        try:
            covariance = list(msg.pose.covariance)
            x = float(msg.pose.pose.position.x)
            y = float(msg.pose.pose.position.y)
            yaw = self._normalize_angle(
                self._yaw_from_quaternion(msg.pose.pose.orientation))
            var_x = max(0.0, float(covariance[0]))
            var_y = max(0.0, float(covariance[7]))
            var_yaw = max(0.0, float(covariance[35]))
            values = (x, y, yaw, var_x, var_y, var_yaw)
            if not all(math.isfinite(value) for value in values):
                return
            with self._amcl_lock:
                self._amcl_seq += 1
                sample = {
                    'seq': self._amcl_seq,
                    'time': time.monotonic(),
                    'x': x,
                    'y': y,
                    'yaw': yaw,
                    'var_x': var_x,
                    'var_y': var_y,
                    'var_yaw': var_yaw,
                    'odom_pose': self._get_latest_odom_pose(max_age=1.0),
                }
                self._amcl_samples.append(sample)
                self._amcl_last_monotonic = sample['time']
                self._amcl_last_covariance = (var_x, var_y, var_yaw)
                self._amcl_last_pose = (x, y, yaw)
            drift = self._startup_dock_drift(sample)
            if drift is not None:
                self._navigation_localization_ready.clear()
                if not self._startup_dock_drift_reported:
                    self._startup_dock_drift_reported = True
                    self._mark_pose_untrusted(
                        f'AMCL drifted {drift:.3f} m from confirmed dock startup pose')
                else:
                    self._pose_trusted.clear()
        except Exception as error:
            logger.warning('Ignoring invalid AMCL pose sample: %s', error)


    def _startup_dock_drift(self, sample):
        """桩位先验在首次导航前应保持与静止 AMCL 位姿一致。"""
        expected = self._startup_dock_prior
        if not self._startup_dock_guard_active or expected is None or sample is None:
            return None
        distance = math.hypot(
            sample['x'] - expected[0], sample['y'] - expected[1])
        return distance if distance > 0.20 else None


    def _release_startup_dock_guard(self):
        if self._startup_dock_guard_active:
            self._startup_dock_guard_active = False
            logger.info('Dock startup pose guard released for navigation')


    def _amcl_snapshot(self):
        with self._amcl_lock:
            if not self._amcl_samples:
                return None
            sample = dict(self._amcl_samples[-1])
        sample['age_sec'] = max(0.0, time.monotonic() - sample['time'])
        sample['std_x'] = math.sqrt(sample['var_x'])
        sample['std_y'] = math.sqrt(sample['var_y'])
        sample['std_yaw'] = math.sqrt(sample['var_yaw'])
        return sample


    def _amcl_covariance_ok(self, sample, startup=False):
        if not sample:
            return False
        xy_limit = (
            self.amcl_ready_xy_std_max if startup
            else self.amcl_runtime_xy_std_max)
        yaw_limit = (
            self.amcl_ready_yaw_std_max if startup
            else self.amcl_runtime_yaw_std_max)
        return (
            sample['std_x'] <= xy_limit and
            sample['std_y'] <= xy_limit and
            sample['std_yaw'] <= yaw_limit)


    def _amcl_stationary_since_sample(self, sample):
        """只有新鲜里程计证明自上次定位后未移动，才允许 AMCL 安静。"""
        reference = sample.get('odom_pose')
        if reference is None:
            return False
        motion = self._get_motion_snapshot()
        if motion['cmd_vel_active']:
            return False
        current = self._get_latest_odom_pose(max_age=1.0)
        if current is None or not all(math.isfinite(v) for v in (*reference, *current)):
            return False
        with self._odom_lock:
            velocity = self._latest_odom.twist.twist
            values = (velocity.linear.x, velocity.linear.y, velocity.angular.z)
        if not all(math.isfinite(v) for v in values):
            return False
        return (math.hypot(current[0] - reference[0], current[1] - reference[1]) <= 0.005
                and abs(self._normalize_angle(current[2] - reference[2])) <= 0.01
                and math.hypot(values[0], values[1]) <= 0.005
                and abs(values[2]) <= 0.005)


    def _amcl_runtime_health(self, require_converged=False, refresh_stale=False):
        """静止时验证里程计、协方差和 TF，运动或证据不足时再验证位姿新鲜度。"""
        #if getattr(self, '_dock_amcl_hold', False):
        #    return False, 'ArUco docking owns local odometry; AMCL updates are paused'
        process_state = None
        if self.navigation_manager is not None:
            try:
                process_state = self.navigation_manager.get_slam_state().get('state')
            except Exception:
                pass
        if process_state and str(process_state).startswith('MAPPING'):
            return False, f'navigation localization unavailable in {process_state}'

        sample = self._amcl_snapshot()
        if sample is None:
            return False, 'AMCL pose unavailable'
        drift = self._startup_dock_drift(sample)
        if drift is not None:
            return False, f'AMCL drifted {drift:.3f} m from the confirmed dock pose'

        # 静止时位姿消息不更新是正常行为，不能用强制激光匹配充当在线心跳。
        if self._amcl_stationary_since_sample(sample):
            if not self._amcl_covariance_ok(sample, startup=require_converged):
                return False, 'Stationary AMCL covariance too large'
            base_ok, base_reason = self._check_pose_health()
            if not base_ok:
                return False, base_reason
            return True, 'AMCL stationary; odometry and map->base_link TF remain healthy'

        freshness = evaluate_amcl_freshness(
            sample['age_sec'], self.amcl_max_age_sec, self.amcl_hard_max_age_sec)
        if freshness.should_refresh:
            start_seq = int(sample['seq'])
            requested = self._request_amcl_nomotion_update()
            if refresh_stale and (requested or freshness.hard_stale):
                refreshed = self._wait_for_amcl_sample_after(
                    start_seq, self.amcl_refresh_wait_sec)
                if refreshed is not None:
                    sample = refreshed
                    freshness = evaluate_amcl_freshness(
                        sample['age_sec'], self.amcl_max_age_sec,
                        self.amcl_hard_max_age_sec)

        if not freshness.usable:
            return False, freshness.reason
        if not self._amcl_covariance_ok(sample, startup=require_converged):
            return False, (
                'AMCL covariance too large '
                f"(std_x={sample['std_x']:.2f}, std_y={sample['std_y']:.2f}, "
                f"std_yaw={sample['std_yaw']:.2f})")
        base_ok, base_reason = self._check_pose_health()
        if not base_ok:
            return False, base_reason
        if freshness.should_refresh:
            return True, freshness.reason
        return True, 'AMCL and map->base_link TF are healthy'


    def _wait_for_amcl_sample_after(self, start_seq, timeout_sec):
        """在限定时间内重试无运动更新，等待新位姿回调。"""
        deadline = time.monotonic() + max(0.0, float(timeout_sec))
        poll = max(0.01, float(self.amcl_refresh_poll_sec))
        while time.monotonic() < deadline:
            sample = self._amcl_snapshot()
            if sample is not None and int(sample['seq']) > int(start_seq):
                return sample
            self._request_amcl_nomotion_update()
            time.sleep(poll)
        return None


    def _request_amcl_nomotion_update(self):
        """Ask AMCL for a stationary update and report whether it was sent."""
        client = self._amcl_nomotion_update_client
        now = time.monotonic()
        if client is None or now - self._amcl_nomotion_update_last < 1.0:
            return False
        try:
            if not client.service_is_ready():
                return False
            client.call_async(Empty.Request())
            # Rate-limit only requests that were actually handed to ROS.
            self._amcl_nomotion_update_last = now
            return True
        except Exception as error:
            logger.debug('AMCL no-motion update request failed: %s', error)
            return False


    def _wait_amcl_convergence(
            self, start_seq, timeout_sec, expected_pose=None,
            max_seed_distance=None, max_seed_yaw=None):
        deadline = time.monotonic() + max(1.0, float(timeout_sec))
        while time.monotonic() < deadline:
            # 静止在充电桩上时，AMCL 不一定会因运动阈值自动连续发布位姿。
            # 主动请求无运动更新，让启动收敛仍然使用多帧一致性判断。
            self._request_amcl_nomotion_update()
            with self._amcl_lock:
                samples = [
                    dict(item) for item in self._amcl_samples
                    if int(item['seq']) > int(start_seq)
                ]
            if len(samples) >= 3:
                recent = samples[-3:]
                latest = recent[-1]
                latest['age_sec'] = max(
                    0.0, time.monotonic() - latest['time'])
                latest['std_x'] = math.sqrt(latest['var_x'])
                latest['std_y'] = math.sqrt(latest['var_y'])
                latest['std_yaw'] = math.sqrt(latest['var_yaw'])
                if self._amcl_covariance_ok(latest, startup=True):
                    ref = recent[-1]
                    position_spread = max(
                        math.hypot(item['x'] - ref['x'], item['y'] - ref['y'])
                        for item in recent)
                    yaw_spread = max(
                        abs(self._normalize_angle(item['yaw'] - ref['yaw']))
                        for item in recent)
                    seed_ok = True
                    if expected_pose is not None and max_seed_distance is not None:
                        seed_ok = (
                            math.hypot(
                                ref['x'] - float(expected_pose[0]),
                                ref['y'] - float(expected_pose[1]))
                            <= float(max_seed_distance))
                    if expected_pose is not None and max_seed_yaw is not None:
                        # 桩位必须同时满足位置、朝向和不确定度，不能只看三帧稳定。
                        seed_ok = (seed_ok and
                            abs(self._normalize_angle(ref['yaw'] - expected_pose[2])) <= max_seed_yaw
                            and latest['std_x'] <= max_seed_distance
                            and latest['std_y'] <= max_seed_distance
                            and latest['std_yaw'] <= max_seed_yaw)
                    base_ok, _ = self._check_pose_health()
                    if (
                        seed_ok and base_ok and
                        position_spread <= self.amcl_stable_position_m and
                        yaw_spread <= self.amcl_stable_yaw_rad
                    ):
                        return (ref['x'], ref['y'], ref['yaw'])
            time.sleep(0.15)
        return None


    def _publish_amcl_prior(self, x, y, theta, xy_std, yaw_std):
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            try:
                if self.navigator.count_subscribers('initialpose') > 0:
                    break
            except Exception:
                pass
            time.sleep(0.2)
        else:
            return False, 'AMCL /initialpose subscriber unavailable', 0

        with self._amcl_lock:
            start_seq = self._amcl_seq
        self.navigator.setInitialPoseByPointWithCovariance(
            x, y, theta, xy_std=xy_std, yaw_std=yaw_std)
        return True, '', start_seq


    def _current_map_pose_or_none(self):
        try:
            if not self.navigator.tf_buffer.can_transform(
                    'map', 'base_link', rclpy.time.Time()):
                return None
            x, y, yaw = self.navigator.getCurrentPose()
        except Exception as error:
            logger.warning('Docking pose snapshot cannot read map pose: %s', error)
            return None
        if not all(math.isfinite(float(value)) for value in (x, y, yaw)):
            return None
        return (float(x), float(y), float(yaw))


    def _begin_docking_localization(self):
        """找码、前进和转向使用实时定位，只有进入倒车阶段才记录重锚起点。"""
        self._docking_pose_snapshot = None
        return True

    def _dock_scan(self):
        with self._scan_lock:
            scan, received = self._last_scan, self._last_scan_monotonic
        if scan is None or not 0 <= time.monotonic() - received <= .5:
            return None
        stamp = scan.header.stamp.sec * 1_000_000_000 + scan.header.stamp.nanosec
        if not -.05 <= time.time() - stamp * 1e-9 <= .5:
            return None
        points = scan_landmarks(scan)
        return (stamp, points) if points is not None else None

    def _dock_reference_key(self, expected):
        with self._static_map_lock:
            if not self._static_map_received:
                return None
            grid = self.static_map_checker
            digest = hashlib.sha256(grid.map_data.tobytes())
            digest.update(repr((grid.width, grid.height, grid.resolution,
                                grid.origin_x, grid.origin_y, tuple(round(v, 6) + 0. for v in expected))).encode())
            return digest.hexdigest()

    def _save_dock_reference(self, expected):
        """仅在真实充电且桩位定位收敛后更新同一地图的激光参照。"""
        scan = self._dock_scan()
        key = self._dock_reference_key(expected)
        if (not key or scan is None or not self._is_charge_signal_active()
                or self.task_manager._stop_sample(time.monotonic()) is None):
            return
        path = os.path.join(self.state_dir_path, 'confirmed_dock_scan.npz')
        np.savez(path + '.tmp.npz', key=key, points=scan[1])
        os.replace(path + '.tmp.npz', path)
        logger.info('已记录确认充电时的桩位激光参照，点数=%d', len(scan[1]))

    def _recover_near_dock(self, snapshot):
        """只在定位未锁定、已停稳且独立扫描吻合时验证近桩候选，不改充电状态。"""
        manager = self.task_manager
        deadline = min(manager._home_task_deadline, time.monotonic() + 10.)
        if (self._pose_navigation_locked() or not self._pose_trusted.is_set()
                or not manager._wait_retrace_stop(min(deadline, time.monotonic() + 1.5), passive=True)):
            return False
        dock = self._dock_startup_pose_from_home_pose(self._load_home_pose_from_current_map())
        if not dock or snapshot['map'] is None or snapshot['odom'] is None:
            return False
        expected = (dock['x'], dock['y'], dock['theta'])
        current = self._get_latest_odom_pose(max_age=.35)
        if current is None:
            return False
        forward, lateral, dyaw, travel = odom_body_motion(snapshot['odom'], current)
        distance = snapshot['distance']
        if (not all(math.isfinite(v) for v in (*expected, *snapshot['map'], forward, lateral, dyaw))
                or forward >= 0 or abs(lateral) > .15 or abs(dyaw) > .25
                or math.dist(snapshot['map'][:2], expected[:2]) > self.home_dock_laser_max_reverse_distance
                or abs(self._normalize_angle(snapshot['map'][2] - expected[2])) > .25
                or (distance is not None and abs(travel - distance) > .12)):
            return False
        path = os.path.join(self.state_dir_path, 'confirmed_dock_scan.npz')
        if not os.path.isfile(path):
            logger.warning('缺少已确认充电时的激光参照，拒绝假定已到桩')
            return False
        with np.load(path, allow_pickle=False) as record:
            if record['key'].item() != self._dock_reference_key(expected):
                return False
            reference = record['points']
        first = self._dock_scan()
        stopped = manager._stop_sample(time.monotonic())
        if (not first or not stopped or manager._recovery_canceled()
                or self._pose_navigation_locked() or self._localization_switching.is_set()
                or not scans_coincide(reference, first[1], check_distance=.20)):
            return False
        generation = self._current_localization_generation()
        self._navigation_localization_ready.clear()
        ok, reason, seq = self._publish_amcl_prior(*expected, .08, .08)
        if not ok:
            logger.warning('近桩重定位先验发布失败：%s', reason)
            return False
        remaining = deadline - time.monotonic()
        if remaining < 1.:
            return False
        stable = self._wait_amcl_convergence(seq, min(8., remaining), expected_pose=expected,
                                             max_seed_distance=.12, max_seed_yaw=.12)
        last = self._dock_scan()
        end = manager._stop_sample(time.monotonic())
        if (stable is None or last is None or last[0] <= first[0] or end is None
                or end[1] <= stopped[1] or end[2] <= stopped[2] or end[3] != stopped[3]
                or math.dist(end[0][:2], stopped[0][:2]) > .01
                or abs(self._normalize_angle(end[0][2] - stopped[0][2])) > .02
                or not scans_coincide(reference, last[1], check_distance=.20)
                or self._current_localization_generation() != generation
                or self._localization_switching.is_set() or self._shutdown_requested.is_set()
                or self._pose_navigation_locked() or not self._pose_trusted.is_set()
                or manager._recovery_canceled() or time.monotonic() > deadline):
            return False
        with self._charge_signal_lock:
            self._dock_departure_pending = True
        self._startup_dock_prior = expected
        self._startup_dock_guard_active = True
        self._startup_dock_drift_reported = False
        self._navigation_localization_ready.set()
        logger.info('近桩激光与静止定位验证通过，充电仍未确认，定位=%s', stable)
        return True

    def _capture_reverse_localization_anchor(self, reverse_distance=None):
        pose = self._current_map_pose_or_none()
        odom = self._get_latest_odom_pose(max_age=0.5)
        self._docking_pose_snapshot = None
        if pose is None or odom is None:
            if reverse_distance is None:
                self._docking_pose_snapshot = {'map': pose, 'odom': odom, 'distance': None}
            logger.warning('倒车定位起点不完整: map=%s odom=%s', pose is not None, odom is not None)
            return False
        self._docking_pose_snapshot = {'map': pose, 'odom': odom, 'distance': reverse_distance}
        logger.info(
            '倒车定位起点: map=(%.3f, %.3f, %.3f) odom=(%.3f, %.3f, %.3f)',
            *pose, *odom)
        return True

    def _reverse_localization_consistent(self, snapshot):
        """比较两个坐标系内相对倒车起点的运动，避免用旧位姿覆盖正常定位。"""
        current_map = self._current_map_pose_or_none()
        current_odom = self._get_latest_odom_pose(max_age=0.5)
        if any(pose is None for pose in (snapshot['map'], snapshot['odom'], current_map, current_odom)):
            return False
        mx, my, myaw, _ = odom_body_motion(snapshot['map'], current_map)
        ox, oy, oyaw, _ = odom_body_motion(snapshot['odom'], current_odom)
        return (math.hypot(mx - ox, my - oy) < REVERSE_SLIP_BODY_MIN_M
                and abs(self._normalize_angle(myaw - oyaw)) <= self.amcl_stable_yaw_rad
                and self._amcl_runtime_health(require_converged=False, refresh_stale=True)[0])

    def _end_docking_localization(self, reverse_completed=False):
        """真实接触沿用充电重定位。无接触时仅在末端倒车完成后验证桩位。"""
        snapshot = self._docking_pose_snapshot
        self._docking_pose_snapshot = None
        if snapshot is None or self._pose_navigation_locked():
            return
        if self._is_charge_signal_active():
            self._on_docking_charge_confirmed(self._load_home_pose_from_current_map())
            return
        if not reverse_completed:
            logger.info('倒车未完成，保留当前位姿')
            return
        try:
            if self._recover_near_dock(snapshot):
                return
        except Exception:
            logger.exception('倒车完成后桩位校验异常')
        self._navigation_localization_ready.clear()
        self._mark_pose_untrusted('倒车完成但未确认充电，桩位重定位未通过校验')

    def _reanchor_after_unconfirmed_dock(self, snapshot):
        """没充上电时，用倒车前地图位姿加里程计行程做一次激光收敛。"""
        if not isinstance(snapshot, dict):
            return False
        map_pose = snapshot.get('map')
        odom_pose = snapshot.get('odom')
        current_odom = self._get_latest_odom_pose(max_age=0.5)
        if map_pose is None or odom_pose is None or current_odom is None:
            logger.warning('充电失败后的定位重锚缺少倒车起点或当前里程计')
            return False
        prior = failed_dock_prior(map_pose, odom_pose, current_odom)
        logger.info(
            '充电未确认，按倒车前位姿重新收敛: travel=%.3f xy_std=%.3f yaw_std=%.3f',
            prior['travel'], prior['xy_std'], prior['yaw_std'])
        self._navigation_localization_ready.clear()
        ok, reason, start_seq = self._publish_amcl_prior(
            prior['x'], prior['y'], prior['yaw'], prior['xy_std'], prior['yaw_std'])
        if not ok:
            logger.warning('充电失败后的定位重锚未能发布: %s', reason)
            return False
        stable = self._wait_slip_reanchor(start_seq, prior, timeout_sec=8.0)
        if stable is None:
            logger.warning('充电失败后的定位重锚没有在里程计行程内收敛')
            return False
        if self._pose_navigation_locked():
            return False
        self._mark_pose_trusted(
            'AMCL re-anchored after unconfirmed docking from the pre-reverse pose')
        self._navigation_localization_ready.set()
        logger.info(
            '充电失败后的定位重锚完成: pose=(%.3f, %.3f, %.3f)', *stable)
        return True


    def _wait_slip_reanchor(self, start_seq, prior, timeout_sec):
        deadline = time.monotonic() + max(1.0, float(timeout_sec))
        origin = (prior['x'], prior['y'], prior['yaw'])
        while time.monotonic() < deadline:
            self._request_amcl_nomotion_update()
            with self._amcl_lock:
                samples = [
                    dict(item) for item in self._amcl_samples
                    if int(item['seq']) > int(start_seq)
                ]
            if len(samples) >= 3:
                recent = samples[-3:]
                latest = recent[-1]
                latest['age_sec'] = max(0.0, time.monotonic() - latest['time'])
                latest['std_x'] = math.sqrt(latest['var_x'])
                latest['std_y'] = math.sqrt(latest['var_y'])
                latest['std_yaw'] = math.sqrt(latest['var_yaw'])
                spread = max(
                    math.hypot(item['x'] - latest['x'], item['y'] - latest['y'])
                    for item in recent)
                yaw_spread = max(
                    abs(self._normalize_angle(item['yaw'] - latest['yaw']))
                    for item in recent)
                pose = (latest['x'], latest['y'], latest['yaw'])
                base_ok, _reason = self._check_pose_health()
                if (
                    self._amcl_covariance_ok(latest, startup=True) and
                    base_ok and
                    spread <= self.amcl_stable_position_m and
                    yaw_spread <= self.amcl_stable_yaw_rad and
                    pose_within_slip_corridor(
                        origin, pose, prior['travel'], prior['dyaw'])
                ):
                    return pose
            time.sleep(0.15)
        return None


    def _on_docking_charge_confirmed(self, home_pose=None):
        """Best-effort AMCL re-anchor after physical charge contact.

        Final close-range docking intentionally runs in a frozen odom frame so
        live map->odom corrections cannot disturb contact acquisition.  Once
        charge contact is confirmed, however, the robot has acquired a strong
        absolute landmark: it is mechanically seated at the calibrated dock
        pose.  Feed that fact back into AMCL so the map pose and laser overlay
        are consistent again before the next navigation task.

        Charging success must never be revoked because AMCL re-anchoring fails;
        failure only leaves localization untrusted until it recovers.
        """
        self._docking_pose_snapshot = None
        try:
            dock_pose = None
            if isinstance(home_pose, dict):
                dock_pose = self._dock_startup_pose_from_home_pose(home_pose)
            if dock_pose is None:
                dock_pose = self._resolve_startup_pose()
            if not dock_pose:
                logger.warning(
                    'Post-dock AMCL re-anchor skipped: calibrated dock pose unavailable')
                return False

            expected = (
                float(dock_pose['x']),
                float(dock_pose['y']),
                self._normalize_angle(float(dock_pose.get('theta', 0.0))),
            )
            logger.info(
                'Post-dock AMCL re-anchor started from confirmed charge contact: '
                'x=%.3f y=%.3f yaw=%.3f', *expected)

            self._navigation_localization_ready.clear()
            ok, reason, start_seq = self._publish_amcl_prior(
                expected[0], expected[1], expected[2],
                self.amcl_post_dock_xy_std, self.amcl_post_dock_yaw_std)
            if not ok:
                self._mark_pose_untrusted(
                    f'post-dock AMCL re-anchor publish failed: {reason}')
                logger.warning(
                    'Post-dock AMCL re-anchor could not publish dock prior: %s', reason)
                return False

            stable = self._wait_amcl_convergence(
                start_seq, self.amcl_post_dock_timeout_sec,
                expected_pose=expected,
                max_seed_distance=self.amcl_post_dock_max_seed_distance,
                max_seed_yaw=0.08)
            if stable is None:
                self._mark_pose_untrusted(
                    'post-dock AMCL did not converge around confirmed dock pose')
                logger.warning(
                    'Post-dock AMCL re-anchor did not converge within %.1fs; '
                    'charging remains valid but navigation localization stays untrusted.',
                    self.amcl_post_dock_timeout_sec)
                return False

            self._startup_dock_prior = expected
            self._startup_dock_guard_active = True
            self._startup_dock_drift_reported = False
            self._mark_pose_trusted(
                'AMCL re-anchored from confirmed charging dock contact')
            try:
                self._save_dock_reference(expected)
            except Exception:
                logger.exception('保存激光参照失败，保留已确认的充电与定位结果')
            self._navigation_localization_ready.set()
            logger.info(
                'Post-dock AMCL re-anchor READY: pose=(%.3f, %.3f, %.3f)',
                stable[0], stable[1], stable[2])
            return True
        except Exception as error:
            self._mark_pose_untrusted(
                f'post-dock AMCL re-anchor exception: {error}')
            logger.exception('Post-dock AMCL re-anchor failed')
            return False


    def _startup_dock_prior_still_safe(self):
        task_active = bool(self.task_manager and self.task_manager.active.is_set())
        return self._dock_departure_pending and not task_active and self._get_state() in (
            RobotState.IDLE, RobotState.CHARGING)


    def _schedule_amcl_bootstrap(self, generation):
        if generation != self._current_localization_generation():
            return False
        executor_ok, reason = self._executor_health()
        if not executor_ok:
            self._mark_pose_untrusted(reason, generation)
            self._amcl_bootstrap_state = 'executor_failed'
            return False
        if not self._startup_dock_prior_still_safe():
            self._mark_pose_untrusted(
                'AMCL startup dock prior is no longer safe after robot movement',
                generation)
            self._amcl_bootstrap_state = 'manual_pose_required'
            return False
        with self._amcl_bootstrap_lock:
            if self._amcl_bootstrap_thread is not None and self._amcl_bootstrap_thread.is_alive():
                return False
            if self._amcl_bootstrap_generation != generation:
                self._amcl_restart_count = 0
                self._amcl_startup_odom = None
                self._amcl_bootstrap_generation = generation
            self._amcl_bootstrap_thread = threading.Thread(
                target=self._restore_initial_pose_when_ready,
                args=(generation,),
                name='AmclDockBootstrap',
                daemon=True)
            self._amcl_bootstrap_thread.start()
            return True


    def _on_static_map_ready(self, generation):
        if self._amcl_bootstrap_state == 'waiting_map':
            self._schedule_amcl_bootstrap(generation)


    def _amcl_bootstrap_recovery_loop(self):
        """只在明确依赖就绪时恢复，不重复已失败的收敛流程。"""
        while not self._shutdown_requested.wait(0.5):
            if self._executor_failed.is_set():
                return
            if self._navigation_localization_ready.is_set():
                continue
            dependency_ready = False
            if self._amcl_bootstrap_state == 'waiting_map':
                with self._static_map_lock:
                    dependency_ready = (
                        self._static_map_received
                        and self._static_map_received_generation ==
                        self._static_map_expected_generation)
            elif self._amcl_bootstrap_state == 'waiting_initialpose':
                try:
                    dependency_ready = self.navigator.count_subscribers('initialpose') > 0
                except Exception:
                    dependency_ready = False
            if dependency_ready:
                self._schedule_amcl_bootstrap(
                    self._current_localization_generation())


    def _apply_manual_amcl_initial_pose(
            self, x, y, theta, generation, previous_pose):
        self._startup_dock_guard_active = False
        self._startup_dock_prior = None
        self._navigation_localization_ready.clear()
        self._localization_switching.set()
        self._set_localization_mode(
            'manual_initial_pose_pending', 'amcl_params.yaml', generation)
        try:
            ok, reason, start_seq = self._publish_amcl_prior(
                x, y, theta,
                self.amcl_manual_xy_std, self.amcl_manual_yaw_std)
            if not ok:
                raise RuntimeError(reason)
            converged = self._wait_amcl_convergence(
                start_seq,
                self.amcl_manual_timeout_sec,
                expected_pose=(x, y, theta),
                max_seed_distance=max(1.5, 3.0 * self.amcl_manual_xy_std))
            if converged is None:
                raise RuntimeError('AMCL did not converge from manual prior')
            if generation != self._current_localization_generation():
                return
            self._set_localization_mode(
                'amcl_localization', 'amcl_params.yaml', generation)
            self._mark_pose_trusted('manual AMCL relocalization converged')
            self._navigation_localization_ready.set()
            logger.info(
                'Manual AMCL relocalization READY: requested=(%.3f, %.3f, %.3f) '
                'converged=(%.3f, %.3f, %.3f)',
                x, y, theta, converged[0], converged[1], converged[2])
            return
        except Exception as error:
            logger.error('Manual AMCL relocalization failed: %s', error)
            if previous_pose is not None:
                logger.warning(
                    'Rolling AMCL back to previously trusted pose '
                    '(%.3f, %.3f, %.3f)', *previous_pose)
                ok, _, start_seq = self._publish_amcl_prior(
                    previous_pose[0], previous_pose[1], previous_pose[2],
                    0.18, 0.18)
                if ok:
                    restored = self._wait_amcl_convergence(
                        start_seq, 8.0,
                        expected_pose=previous_pose,
                        max_seed_distance=0.8)
                    if restored is not None and not self._pose_navigation_locked():
                        self._set_localization_mode(
                            'amcl_localization', 'amcl_params.yaml', generation)
                        self._mark_pose_trusted(
                            'manual AMCL relocalization rolled back safely')
                        self._navigation_localization_ready.set()
                        return
            self._mark_pose_untrusted(
                f'manual AMCL relocalization failed: {error}', generation)
        finally:
            if generation == self._current_localization_generation():
                self._localization_switching.clear()


if __name__ == '__main__':
    raise SystemExit('Use the open_server entry point so the map manager is bound first.')
