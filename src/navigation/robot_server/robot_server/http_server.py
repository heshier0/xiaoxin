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
import glob
import re
from enum import Enum
from flask import Flask, request, jsonify
from flask_cors import CORS

# ROS2 imports
import math
import rclpy
from rclpy.node import Node
from std_srvs.srv import Empty
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

# External module imports
from rclpy.executors import MultiThreadedExecutor
from action_msgs.msg import GoalStatus, GoalStatusArray

from robot_server.robot_navigator import BasicNavigator, TaskResult
from robot_server.slam_process_manager import SlamProcessManager
from robot_server.static_map_checker import StaticMapReachabilityChecker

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
BAG_BASE_DIR = bag_dir()
LOG_BASE_DIR = log_dir()
MAX_BAG_KEEP = 10  # 最多保留的录制文件数量
_STATE = state_dir()
POSE_SAVE_FILE = os.path.join(_STATE, "last_known_pose.json")
RELOCALIZATION_LOCK_FILE = os.path.join(_STATE, "manual_relocalization_required.lock")

logging.basicConfig(
    level=logging.INFO,
    format='[%(asctime)s] [%(levelname)s] [%(threadName)s] %(message)s',
    datefmt='%Y-%m-%d %H:%M:%S',
    force=True
)
logger = logging.getLogger("NavigationServer")
logger.propagate = True # 确保日志向上层传播

def _env_flag(name, default='false'):
    return os.environ.get(name, default).strip().lower() in {'1', 'true', 'yes', 'on'}

QUEUE_START_SKIP_DISTANCE = float(os.environ.get("ROBOT_QUEUE_START_SKIP_DISTANCE", "0.60"))
QUEUE_HEADING_MIN_SEGMENT = float(os.environ.get("ROBOT_QUEUE_HEADING_MIN_SEGMENT", "0.10"))
QUEUE_HOME_PROXIMITY_DISTANCE = float(os.environ.get("ROBOT_QUEUE_HOME_PROXIMITY_DISTANCE", "0.45"))
QUEUE_HOME_YAW_TOLERANCE = float(os.environ.get("ROBOT_QUEUE_HOME_YAW_TOLERANCE", "0.75"))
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
QUEUE_SEGMENT_EARLY_FAILURE_RETRY_WINDOW = float(os.environ.get("ROBOT_QUEUE_SEGMENT_EARLY_FAILURE_RETRY_WINDOW", "3.0"))
QUEUE_SEGMENT_RETRY_DELAY = float(os.environ.get("ROBOT_QUEUE_SEGMENT_RETRY_DELAY", "1.5"))
# Queue segment finalize: aligned with Nav2 (~0.15m) and cmd_vel yaw settle in logs.
QUEUE_SEGMENT_ARRIVAL_TOLERANCE = float(os.environ.get("ROBOT_QUEUE_SEGMENT_ARRIVAL_TOLERANCE", "0.25"))
QUEUE_SEGMENT_FINALIZE_ENABLED = _env_flag("ROBOT_QUEUE_SEGMENT_FINALIZE_ENABLED", "true")
QUEUE_SEGMENT_FINAL_YAW_TOLERANCE = float(os.environ.get("ROBOT_QUEUE_SEGMENT_FINAL_YAW_TOLERANCE", "0.12"))
QUEUE_SEGMENT_FINAL_TIMEOUT = float(os.environ.get("ROBOT_QUEUE_SEGMENT_FINAL_TIMEOUT", "40.0"))
QUEUE_SEGMENT_FINAL_STABLE_HOLD = float(os.environ.get("ROBOT_QUEUE_SEGMENT_FINAL_STABLE_HOLD", "0.4"))
QUEUE_SEGMENT_XY_FAIL_TOLERANCE = float(os.environ.get("ROBOT_QUEUE_SEGMENT_XY_FAIL_TOLERANCE", "0.80"))
QUEUE_START_MAX_GOAL_DISTANCE = float(os.environ.get("ROBOT_QUEUE_START_MAX_GOAL_DISTANCE", "1.20"))
QUEUE_START_GOAL_DISTANCE_WARN_ONLY = _env_flag("ROBOT_QUEUE_START_GOAL_DISTANCE_WARN_ONLY", "true")
QUEUE_STUCK_RECOVERY_ENABLED = _env_flag("ROBOT_QUEUE_STUCK_RECOVERY_ENABLED", "true")
QUEUE_STUCK_TIMEOUT = float(os.environ.get("ROBOT_QUEUE_STUCK_TIMEOUT", "8.0"))
QUEUE_STUCK_MIN_MOVE = float(os.environ.get("ROBOT_QUEUE_STUCK_MIN_MOVE", "0.025"))
QUEUE_STUCK_MIN_YAW = float(os.environ.get("ROBOT_QUEUE_STUCK_MIN_YAW", "0.05"))
QUEUE_STUCK_GOAL_DISTANCE_SKIP = float(os.environ.get("ROBOT_QUEUE_STUCK_GOAL_DISTANCE_SKIP", "0.35"))
QUEUE_STUCK_MAX_RECOVERIES = int(os.environ.get("ROBOT_QUEUE_STUCK_MAX_RECOVERIES", "4"))
QUEUE_STUCK_BACKUP_DIST = float(os.environ.get("ROBOT_QUEUE_STUCK_BACKUP_DIST", "0.30"))
QUEUE_STUCK_BACKUP_SPEED = float(os.environ.get("ROBOT_QUEUE_STUCK_BACKUP_SPEED", "0.05"))
QUEUE_STUCK_BACKUP_TIMEOUT = float(os.environ.get("ROBOT_QUEUE_STUCK_BACKUP_TIMEOUT", "16.0"))
QUEUE_STUCK_SPIN_DIST = float(os.environ.get("ROBOT_QUEUE_STUCK_SPIN_DIST", "0.18"))
QUEUE_STUCK_SPIN_TIMEOUT = float(os.environ.get("ROBOT_QUEUE_STUCK_SPIN_TIMEOUT", "12.0"))
QUEUE_STUCK_POST_BACKUP_SPIN_DIST = float(os.environ.get("ROBOT_QUEUE_STUCK_POST_BACKUP_SPIN_DIST", "0.28"))
QUEUE_STUCK_SIDE_CLEARANCE_DEADBAND = float(os.environ.get("ROBOT_QUEUE_STUCK_SIDE_CLEARANCE_DEADBAND", "0.04"))
QUEUE_STUCK_SCAN_MAX_AGE = float(os.environ.get("ROBOT_QUEUE_STUCK_SCAN_MAX_AGE", "0.6"))
QUEUE_STUCK_LASER_OFFSET_X = float(os.environ.get("ROBOT_QUEUE_STUCK_LASER_OFFSET_X", "0.3862"))
QUEUE_STUCK_LASER_OFFSET_Y = float(os.environ.get("ROBOT_QUEUE_STUCK_LASER_OFFSET_Y", "0.0"))
QUEUE_STUCK_LASER_YAW = float(os.environ.get("ROBOT_QUEUE_STUCK_LASER_YAW", "0.0"))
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
QUEUE_DOORWAY_CENTERING_SPEED = float(os.environ.get("ROBOT_QUEUE_DOORWAY_CENTERING_SPEED", "0.09"))
QUEUE_DOORWAY_CENTERING_MIN_FRONT = float(os.environ.get("ROBOT_QUEUE_DOORWAY_CENTERING_MIN_FRONT", "0.42"))
QUEUE_DOORWAY_CENTERING_MIN_SIDE = float(os.environ.get("ROBOT_QUEUE_DOORWAY_CENTERING_MIN_SIDE", "0.24"))
QUEUE_DOORWAY_CENTERING_SIDE_GAIN = float(os.environ.get("ROBOT_QUEUE_DOORWAY_CENTERING_SIDE_GAIN", "0.75"))
QUEUE_DOORWAY_CENTERING_YAW_GAIN = float(os.environ.get("ROBOT_QUEUE_DOORWAY_CENTERING_YAW_GAIN", "0.30"))
QUEUE_DOORWAY_CENTERING_MAX_WZ = float(os.environ.get("ROBOT_QUEUE_DOORWAY_CENTERING_MAX_WZ", "0.18"))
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
SINGLE_FINAL_REFINE_TIMEOUT = float(os.environ.get("ROBOT_SINGLE_FINAL_REFINE_TIMEOUT", "70.0"))
SINGLE_FINAL_STABLE_HOLD_SEC = float(os.environ.get("ROBOT_SINGLE_FINAL_STABLE_HOLD_SEC", "0.6"))
SINGLE_FINAL_YAW_DEADBAND = float(os.environ.get("ROBOT_SINGLE_FINAL_YAW_DEADBAND", "0.03"))
SINGLE_FINAL_MIN_SPIN_DELTA = float(os.environ.get("ROBOT_SINGLE_FINAL_MIN_SPIN_DELTA", "0.10"))
SINGLE_APPROACH_BEARING_ENABLED = _env_flag("ROBOT_SINGLE_APPROACH_BEARING_ENABLED", "false")
# Final tag orientation is converged by low-rate cmd_vel by default. Nav2 Spin is optional only.
SINGLE_FINAL_USE_NAV2_SPIN = _env_flag("ROBOT_SINGLE_FINAL_USE_NAV2_SPIN", "false")
SINGLE_FINAL_ALIGN_MIN_SPEED = float(os.environ.get("ROBOT_SINGLE_FINAL_ALIGN_MIN_SPEED", "0.02"))
SINGLE_FINAL_ALIGN_MAX_SPEED = float(os.environ.get("ROBOT_SINGLE_FINAL_ALIGN_MAX_SPEED", "0.08"))
SINGLE_FINAL_DIRECT_YAW_GAIN = float(os.environ.get("ROBOT_SINGLE_FINAL_DIRECT_YAW_GAIN", "0.14"))
SINGLE_FINAL_NAV_WAIT_TIMEOUT = float(os.environ.get("ROBOT_SINGLE_FINAL_NAV_WAIT_TIMEOUT", "120.0"))
DIRECT_CMD_TOPIC = os.environ.get("ROBOT_DIRECT_CMD_TOPIC", "/cmd_vel_pre_collision")
POST_GOAL_REFINE_ENABLED = _env_flag("ROBOT_POST_GOAL_REFINE_ENABLED", "true")
STARTUP_DOCKING_STATUS_TIMEOUT = float(os.environ.get("ROBOT_STARTUP_DOCKING_STATUS_TIMEOUT", "12.0"))
STARTUP_DOCK_RECOVERY_CHECK_INTERVAL_SEC = float(
    os.environ.get("ROBOT_STARTUP_DOCK_RECOVERY_CHECK_INTERVAL_SEC", "2.0"))
POSE_PERSISTENCE_ENABLED = _env_flag("ROBOT_POSE_PERSISTENCE_ENABLED", "false")
AUTO_RESTORE_LAST_POSE = _env_flag("ROBOT_AUTO_RESTORE_LAST_POSE", "false")
AUTO_RESTORE_HOME_POSE_WHEN_CHARGING = _env_flag("ROBOT_AUTO_RESTORE_HOME_POSE_WHEN_CHARGING", "false")
AUTO_RESTORE_DOCK_POSE_WHEN_CHARGING = _env_flag("ROBOT_AUTO_RESTORE_DOCK_POSE_WHEN_CHARGING", "true")
STARTUP_DOCK_REVERSE_YAW = _env_flag("ROBOT_STARTUP_DOCK_REVERSE_YAW", "false")
STARTUP_DOCK_FORWARD_OFFSET = float(os.environ.get("ROBOT_STARTUP_DOCK_FORWARD_OFFSET", "0.0"))
STARTUP_DOCK_LATERAL_OFFSET = float(os.environ.get("ROBOT_STARTUP_DOCK_LATERAL_OFFSET", "0.0"))
# Non-dock startup cannot be made reliable from 2D lidar alone in repeated corridors.
# Only restore automatically when a deterministic startup pose source is available.
AUTO_LOCALIZE_ON_BOOT = _env_flag("ROBOT_AUTO_LOCALIZE_ON_BOOT", "false")
BOOT_LOCALIZATION_READY_TIMEOUT_SEC = float(os.environ.get("ROBOT_BOOT_LOCALIZATION_READY_TIMEOUT_SEC", "90.0"))
BOOT_INITIAL_POSE_SUB_TIMEOUT_SEC = float(os.environ.get("ROBOT_BOOT_INITIAL_POSE_SUB_TIMEOUT_SEC", "30.0"))
BOOT_INITIAL_POSE_SETTLE_SEC = float(os.environ.get("ROBOT_BOOT_INITIAL_POSE_SETTLE_SEC", "3.0"))
BOOT_GLOBAL_STABLE_SEC = float(os.environ.get("ROBOT_BOOT_GLOBAL_STABLE_SEC", "5.0"))
BOOT_GLOBAL_SAMPLE_INTERVAL_SEC = float(os.environ.get("ROBOT_BOOT_GLOBAL_SAMPLE_INTERVAL_SEC", "1.0"))
BOOT_GLOBAL_MAX_POSITION_DRIFT_M = float(os.environ.get("ROBOT_BOOT_GLOBAL_MAX_POSITION_DRIFT_M", "0.12"))
BOOT_GLOBAL_MAX_YAW_DRIFT_RAD = float(os.environ.get("ROBOT_BOOT_GLOBAL_MAX_YAW_DRIFT_RAD", "0.08"))
BOOT_GLOBAL_MIN_DISTANCE_FROM_ORIGIN_M = float(os.environ.get("ROBOT_BOOT_GLOBAL_MIN_DISTANCE_FROM_ORIGIN_M", "0.30"))
STARTUP_ACTIVE_RELOCALIZATION_ENABLED = _env_flag("ROBOT_STARTUP_ACTIVE_RELOCALIZATION_ENABLED", "true")
STARTUP_ACTIVE_RELOCALIZATION_DELAY_SEC = float(os.environ.get("ROBOT_STARTUP_ACTIVE_RELOCALIZATION_DELAY_SEC", "20.0"))
STARTUP_ACTIVE_RELOCALIZATION_ANGULAR_SPEED = float(os.environ.get("ROBOT_STARTUP_ACTIVE_RELOCALIZATION_ANGULAR_SPEED", "0.22"))
STARTUP_ACTIVE_RELOCALIZATION_DURATION_SEC = float(os.environ.get("ROBOT_STARTUP_ACTIVE_RELOCALIZATION_DURATION_SEC", "32.0"))
STARTUP_ACTIVE_RELOCALIZATION_SETTLE_SEC = float(os.environ.get("ROBOT_STARTUP_ACTIVE_RELOCALIZATION_SETTLE_SEC", "12.0"))
STARTUP_GLOBAL_CONFIDENCE_REQUIRED = _env_flag("ROBOT_STARTUP_GLOBAL_CONFIDENCE_REQUIRED", "false")
STARTUP_GLOBAL_MIN_CONSTRAINT_SCORE = float(os.environ.get("ROBOT_STARTUP_GLOBAL_MIN_CONSTRAINT_SCORE", "85.0"))
STARTUP_GLOBAL_MIN_CONSTRAINT_COUNT = int(os.environ.get("ROBOT_STARTUP_GLOBAL_MIN_CONSTRAINT_COUNT", "2"))
STARTUP_LOCALIZATION_CONFIG = os.environ.get(
    "ROBOT_STARTUP_LOCALIZATION_CONFIG", "m10p_2d_localization.lua")
NAVIGATION_LOCALIZATION_CONFIG = os.environ.get(
    "ROBOT_NAVIGATION_LOCALIZATION_CONFIG", "m10p_2d_localization.lua")
AUTO_SWITCH_TO_NAVIGATION_LOCALIZATION = _env_flag("ROBOT_AUTO_SWITCH_TO_NAVIGATION_LOCALIZATION", "true")
LOCALIZATION_SWITCH_READY_TIMEOUT_SEC = float(os.environ.get("ROBOT_LOCALIZATION_SWITCH_READY_TIMEOUT_SEC", "45.0"))
LOCALIZATION_SWITCH_SETTLE_SEC = float(os.environ.get("ROBOT_LOCALIZATION_SWITCH_SETTLE_SEC", "2.0"))
POSE_HEALTH_MAX_TF_AGE_SEC = float(os.environ.get("ROBOT_POSE_HEALTH_MAX_TF_AGE_SEC", "1.20"))
POSE_HEALTH_MAP_MARGIN_M = float(os.environ.get("ROBOT_POSE_HEALTH_MAP_MARGIN_M", "0.20"))
POSE_HEALTH_MAX_JUMP_M = float(os.environ.get("ROBOT_POSE_HEALTH_MAX_JUMP_M", "0.75"))
POSE_HEALTH_MAX_SPEED_MPS = float(os.environ.get("ROBOT_POSE_HEALTH_MAX_SPEED_MPS", "1.2"))
POSE_HEALTH_MAX_CONSECUTIVE_JUMPS = int(
    os.environ.get("ROBOT_POSE_HEALTH_MAX_CONSECUTIVE_JUMPS", "2"))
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
HOME_DOCK_DIRECT_ALIGN_MIN_SPEED = float(os.environ.get("ROBOT_HOME_DOCK_DIRECT_ALIGN_MIN_SPEED", "0.035"))
HOME_DOCK_DIRECT_ALIGN_MAX_SPEED = float(os.environ.get("ROBOT_HOME_DOCK_DIRECT_ALIGN_MAX_SPEED", "0.18"))
HOME_DOCK_APPROACH_ENABLED = _env_flag("ROBOT_HOME_DOCK_APPROACH_ENABLED", "true")
HOME_DOCK_APPROACH_DISTANCE = float(os.environ.get("ROBOT_HOME_DOCK_APPROACH_DISTANCE", "0.55"))
HOME_DOCK_APPROACH_RETRIES = int(os.environ.get("ROBOT_HOME_DOCK_APPROACH_RETRIES", "2"))
HOME_DOCK_APPROACH_TIMEOUT = float(os.environ.get("ROBOT_HOME_DOCK_APPROACH_TIMEOUT", "90.0"))
HOME_DOCK_FINAL_TIMEOUT = float(os.environ.get("ROBOT_HOME_DOCK_FINAL_TIMEOUT", "60.0"))
HOME_DOCK_BACK_IN_YAW_TOLERANCE = float(os.environ.get("ROBOT_HOME_DOCK_BACK_IN_YAW_TOLERANCE", "0.05"))
HOME_DOCK_BACK_IN_ALIGN_TIMEOUT = float(os.environ.get("ROBOT_HOME_DOCK_BACK_IN_ALIGN_TIMEOUT", "30.0"))
HOME_DOCK_BACK_IN_ALIGN_MIN_SPEED = float(os.environ.get("ROBOT_HOME_DOCK_BACK_IN_ALIGN_MIN_SPEED", "0.025"))
HOME_DOCK_BACK_IN_ALIGN_MAX_SPEED = float(os.environ.get("ROBOT_HOME_DOCK_BACK_IN_ALIGN_MAX_SPEED", "0.12"))
LEAVE_CHARGER_WAIT_SEC = float(os.environ.get("ROBOT_LEAVE_CHARGER_WAIT_SEC", "14.0"))
LEAVE_CHARGER_MAX_ATTEMPTS = int(os.environ.get("ROBOT_LEAVE_CHARGER_MAX_ATTEMPTS", "3"))
LEAVE_CHARGER_STABLE_SEC = float(os.environ.get("ROBOT_LEAVE_CHARGER_STABLE_SEC", "1.0"))
LEAVE_CHARGER_DISPLAY_SEC = float(os.environ.get("ROBOT_LEAVE_CHARGER_DISPLAY_SEC", "2.0"))

class DockingClient:
    """负责与 auto_docking_node 通信的 ROS2 客户端"""
    def __init__(self, node_name='docking_client'):
        self.node = Node(node_name)
        self.last_status = None
        self._lock = threading.Lock()

        # 订阅对接节点的状态
        self.node.create_subscription(String, '/docking/status', self._status_cb, 10)
        self.start_client = self.node.create_client(Empty, '/start_docking')
        self.start_aligned_client = self.node.create_client(Empty, '/start_docking_aligned')
        self.leave_client = self.node.create_client(Empty, '/leave_charger')

    def _status_cb(self, msg: String):
        with self._lock:
            self.last_status = msg.data

    def get_status(self):
        with self._lock:
            return self.last_status

    def start_docking(self, timeout=10.0):
        if not self.start_client.wait_for_service(timeout_sec=2.0):
            return False
        req = Empty.Request()
        fut = self.start_client.call_async(req)
        return True # 异步触发成功

    def start_docking_aligned(self, timeout=10.0):
        if not self.start_aligned_client.wait_for_service(timeout_sec=2.0):
            return False
        req = Empty.Request()
        self.start_aligned_client.call_async(req)
        return True

    def leave_charger(self, timeout=10.0):
        if not self.leave_client.wait_for_service(timeout_sec=2.0):
            return False
        req = Empty.Request()
        self.leave_client.call_async(req)
        return True

class NavigationServer:
    def __init__(self, host='0.0.0.0', port=2333, debug=False):
        if not rclpy.ok():
            rclpy.init()
        self.host = host
        self.port = port
        self.debug = debug
        self.app = Flask(__name__)
        CORS(self.app)
        
        if not debug:
            logging.getLogger('werkzeug').setLevel(logging.ERROR)

        # 线程安全的状态管理
        self._state_lock = threading.Lock()
        self._current_state = RobotState.IDLE
        
        self.navigator = BasicNavigator()
        self.navigation_manager = None
        self.nav_thread = None
        self.bag_process = None
        self._motion_lock = threading.Lock()
        self._last_cmd_vel_time = 0.0
        self._last_cmd_vel = (0.0, 0.0)
        self._active_action_until = {}
        self._charge_signal_lock = threading.Lock()
        self._charge_signal_active = None
        self._charge_signal_time = 0.0
        self._scan_lock = threading.Lock()
        self._last_scan = None
        self._last_scan_time = 0.0

        # 静态地图可达性检测器
        self.static_map_checker = StaticMapReachabilityChecker()
        self._static_map_lock = threading.Lock()
        self._static_map_received = False

        # 确保录制目录存在
        if not os.path.exists(BAG_BASE_DIR):
            os.makedirs(BAG_BASE_DIR)

        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.navigator)
        self.cmd_vel_pub = self.navigator.create_publisher(Twist, DIRECT_CMD_TOPIC, 10)
        logger.info("Direct finalize cmd_vel publisher uses %s", DIRECT_CMD_TOPIC)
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
        self.spin_thread.start()

        # 日志穿透相关
        self.log_buffer = []
        self._log_lock = threading.Lock()
        self.max_log_count = 50
        self.queue_start_skip_distance = QUEUE_START_SKIP_DISTANCE
        self.queue_heading_min_segment = QUEUE_HEADING_MIN_SEGMENT
        self.queue_home_proximity_distance = QUEUE_HOME_PROXIMITY_DISTANCE
        self.queue_home_yaw_tolerance = QUEUE_HOME_YAW_TOLERANCE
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
        self.queue_segment_early_failure_retry_window = QUEUE_SEGMENT_EARLY_FAILURE_RETRY_WINDOW
        self.queue_segment_retry_delay = QUEUE_SEGMENT_RETRY_DELAY
        self.queue_segment_arrival_tolerance = max(0.02, QUEUE_SEGMENT_ARRIVAL_TOLERANCE)
        self.queue_segment_finalize_enabled = QUEUE_SEGMENT_FINALIZE_ENABLED
        self.queue_segment_final_yaw_tolerance = max(0.02, QUEUE_SEGMENT_FINAL_YAW_TOLERANCE)
        self.queue_segment_final_timeout = max(5.0, QUEUE_SEGMENT_FINAL_TIMEOUT)
        self.queue_segment_final_stable_hold = max(0.0, QUEUE_SEGMENT_FINAL_STABLE_HOLD)
        self.queue_segment_xy_fail_tolerance = max(
            self.queue_segment_arrival_tolerance, QUEUE_SEGMENT_XY_FAIL_TOLERANCE)
        self.queue_start_max_goal_distance = max(0.20, QUEUE_START_MAX_GOAL_DISTANCE)
        self.queue_start_goal_distance_warn_only = QUEUE_START_GOAL_DISTANCE_WARN_ONLY
        self.queue_stuck_recovery_enabled = QUEUE_STUCK_RECOVERY_ENABLED
        self.queue_stuck_timeout = max(1.0, QUEUE_STUCK_TIMEOUT)
        self.queue_stuck_min_move = max(0.0, QUEUE_STUCK_MIN_MOVE)
        self.queue_stuck_min_yaw = max(0.0, QUEUE_STUCK_MIN_YAW)
        self.queue_stuck_goal_distance_skip = max(0.0, QUEUE_STUCK_GOAL_DISTANCE_SKIP)
        self.queue_stuck_max_recoveries = max(0, QUEUE_STUCK_MAX_RECOVERIES)
        self.queue_stuck_backup_dist = max(0.0, QUEUE_STUCK_BACKUP_DIST)
        self.queue_stuck_backup_speed = max(0.005, QUEUE_STUCK_BACKUP_SPEED)
        self.queue_stuck_backup_timeout = max(1.0, QUEUE_STUCK_BACKUP_TIMEOUT)
        self.queue_stuck_spin_dist = max(0.0, QUEUE_STUCK_SPIN_DIST)
        self.queue_stuck_spin_timeout = max(1.0, QUEUE_STUCK_SPIN_TIMEOUT)
        self.queue_stuck_post_backup_spin_dist = max(0.0, QUEUE_STUCK_POST_BACKUP_SPIN_DIST)
        self.queue_stuck_side_clearance_deadband = max(0.0, QUEUE_STUCK_SIDE_CLEARANCE_DEADBAND)
        self.queue_stuck_scan_max_age = max(0.05, QUEUE_STUCK_SCAN_MAX_AGE)
        self.queue_stuck_laser_offset_x = QUEUE_STUCK_LASER_OFFSET_X
        self.queue_stuck_laser_offset_y = QUEUE_STUCK_LASER_OFFSET_Y
        self.queue_stuck_laser_cos_yaw = math.cos(QUEUE_STUCK_LASER_YAW)
        self.queue_stuck_laser_sin_yaw = math.sin(QUEUE_STUCK_LASER_YAW)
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
        self.queue_odom_map_fusion_enabled = QUEUE_ODOM_MAP_FUSION_ENABLED
        self.queue_odom_map_divergence_threshold_m = max(
            0.2, QUEUE_ODOM_MAP_DIVERGENCE_THRESHOLD_M)
        self.queue_odom_map_fusion_min_travel_m = max(
            0.5, QUEUE_ODOM_MAP_FUSION_MIN_TRAVEL_M)
        self.queue_odom_map_fusion_cooldown_sec = max(
            0.5, QUEUE_ODOM_MAP_FUSION_COOLDOWN_SEC)
        self._wheel_odom_lock = threading.Lock()
        self._latest_wheel_odom = None
        self._last_odom_map_fusion_time = 0.0
        self.boot_global_stable_sec = max(0.0, BOOT_GLOBAL_STABLE_SEC)
        self.boot_global_sample_interval_sec = max(0.2, BOOT_GLOBAL_SAMPLE_INTERVAL_SEC)
        self.boot_global_max_position_drift_m = max(0.0, BOOT_GLOBAL_MAX_POSITION_DRIFT_M)
        self.boot_global_max_yaw_drift_rad = max(0.0, BOOT_GLOBAL_MAX_YAW_DRIFT_RAD)
        self.boot_global_min_distance_from_origin_m = max(0.0, BOOT_GLOBAL_MIN_DISTANCE_FROM_ORIGIN_M)
        self.startup_active_relocalization_enabled = STARTUP_ACTIVE_RELOCALIZATION_ENABLED
        self.startup_active_relocalization_delay_sec = max(0.0, STARTUP_ACTIVE_RELOCALIZATION_DELAY_SEC)
        self.startup_active_relocalization_angular_speed = STARTUP_ACTIVE_RELOCALIZATION_ANGULAR_SPEED
        self.startup_active_relocalization_duration_sec = max(0.0, STARTUP_ACTIVE_RELOCALIZATION_DURATION_SEC)
        self.startup_active_relocalization_settle_sec = max(1.0, STARTUP_ACTIVE_RELOCALIZATION_SETTLE_SEC)
        self.startup_global_confidence_required = STARTUP_GLOBAL_CONFIDENCE_REQUIRED
        self.startup_global_min_constraint_score = max(0.0, STARTUP_GLOBAL_MIN_CONSTRAINT_SCORE)
        self.startup_global_min_constraint_count = max(0, STARTUP_GLOBAL_MIN_CONSTRAINT_COUNT)
        self._startup_global_log_snapshot = None
        self.home_dock_position_tolerance = HOME_DOCK_POSITION_TOLERANCE
        self.home_dock_yaw_tolerance = HOME_DOCK_YAW_TOLERANCE
        self.home_dock_lateral_tolerance = HOME_DOCK_LATERAL_TOLERANCE
        self.home_dock_longitudinal_tolerance = HOME_DOCK_LONGITUDINAL_TOLERANCE
        self.home_dock_refine_attempts = max(0, HOME_DOCK_REFINE_ATTEMPTS)
        self.home_dock_refine_timeout = HOME_DOCK_REFINE_TIMEOUT
        self.home_dock_direct_align_timeout = HOME_DOCK_DIRECT_ALIGN_TIMEOUT
        self.home_dock_direct_align_min_speed = HOME_DOCK_DIRECT_ALIGN_MIN_SPEED
        self.home_dock_direct_align_max_speed = HOME_DOCK_DIRECT_ALIGN_MAX_SPEED
        self.home_dock_approach_enabled = HOME_DOCK_APPROACH_ENABLED
        self.home_dock_approach_distance = HOME_DOCK_APPROACH_DISTANCE
        self.home_dock_approach_retries = max(0, HOME_DOCK_APPROACH_RETRIES)
        self.home_dock_approach_timeout = HOME_DOCK_APPROACH_TIMEOUT
        self.home_dock_final_timeout = HOME_DOCK_FINAL_TIMEOUT
        self.home_dock_back_in_yaw_tolerance = HOME_DOCK_BACK_IN_YAW_TOLERANCE
        self.home_dock_back_in_align_timeout = HOME_DOCK_BACK_IN_ALIGN_TIMEOUT
        self.home_dock_back_in_align_min_speed = HOME_DOCK_BACK_IN_ALIGN_MIN_SPEED
        self.home_dock_back_in_align_max_speed = HOME_DOCK_BACK_IN_ALIGN_MAX_SPEED
        self._last_pose_health_sample = None
        self._pose_health_jump_count = 0
        self._nav_task_active = threading.Event()
        self._navigation_status_lock = threading.Lock()
        self._navigation_phase = "idle"
        self._last_navigation_result = None
        self._last_navigation_finished_at = None
        self._last_reported_pose = None
        self._last_reported_pose_lock = threading.Lock()
        self._pose_restore_done = threading.Event()
        self._pose_save_enabled = threading.Event()
        self._dock_startup_recovery_running = threading.Event()
        self._dock_startup_recovery_started = False
        self._leaving_charger_display_until = 0.0
        # Navigation health uses this; /current_pose always reports TF pose when available.
        self._pose_trusted = threading.Event()
        self._pose_persistence_started = False
        self._localization_generation = 0
        self._localization_generation_lock = threading.Lock()
        self._localization_mode_lock = threading.Lock()
        self._localization_mode = (
            "navigation_local_initializing"
            if STARTUP_LOCALIZATION_CONFIG == NAVIGATION_LOCALIZATION_CONFIG
            else "startup_global"
        )
        self._localization_config = STARTUP_LOCALIZATION_CONFIG
        self._localization_switching = threading.Event()
        self._navigation_localization_ready = threading.Event()
        startup_pose_restore_enabled = (
            AUTO_LOCALIZE_ON_BOOT
            or AUTO_RESTORE_HOME_POSE_WHEN_CHARGING
            or AUTO_RESTORE_DOCK_POSE_WHEN_CHARGING
            or AUTO_RESTORE_LAST_POSE
        )
        if (
            not AUTO_SWITCH_TO_NAVIGATION_LOCALIZATION
            or (
                STARTUP_LOCALIZATION_CONFIG == NAVIGATION_LOCALIZATION_CONFIG
                and not startup_pose_restore_enabled
            )
        ):
            self._navigation_localization_ready.set()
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

        # 位姿持久化在 set_nav_handle() 后启动，确保当前地图文件已知。

    def _start_pose_persistence(self):
        if self._pose_persistence_started:
            return
        self._pose_persistence_started = True

        need_boot_restore = (
            AUTO_LOCALIZE_ON_BOOT
            or AUTO_RESTORE_HOME_POSE_WHEN_CHARGING
            or AUTO_RESTORE_DOCK_POSE_WHEN_CHARGING
            or AUTO_RESTORE_LAST_POSE
        )
        if need_boot_restore:
            generation = self._current_localization_generation()
            threading.Thread(
                target=self._restore_initial_pose_when_ready,
                args=(generation,),
                name="PoseRestorer",
                daemon=True).start()
        else:
            logger.info(
                "Boot auto-localization off (set ROBOT_AUTO_LOCALIZE_ON_BOOT=true or enable last/charging restore)"
            )
            self._navigation_localization_ready.set()
            self._set_localization_mode("navigation_local", NAVIGATION_LOCALIZATION_CONFIG)
            self._pose_restore_done.set()

        if not POSE_PERSISTENCE_ENABLED:
            logger.info("Pose persistence disabled; periodic last_known save skipped")
        else:
            threading.Thread(target=self._pose_save_loop, name="PoseSaver", daemon=True).start()

        if AUTO_RESTORE_DOCK_POSE_WHEN_CHARGING and not self._dock_startup_recovery_started:
            self._dock_startup_recovery_started = True
            threading.Thread(
                target=self._dock_startup_recovery_loop,
                name="DockStartupRecovery",
                daemon=True).start()

    def _pose_save_loop(self):
        self._pose_restore_done.wait()
        while True:
            time.sleep(5.0)
            if not self._pose_save_enabled.is_set():
                continue
            try:
                if not self.navigator.tf_buffer.can_transform('map', 'base_link', rclpy.time.Time()):
                    continue
                x, y, theta = self.navigator.getCurrentPose()
                self._save_pose_to_file(x, y, theta, source="auto")
            except Exception as e:
                logger.debug("Pose save skipped: %s", e)

    def _dock_startup_recovery_loop(self):
        interval = max(0.5, STARTUP_DOCK_RECOVERY_CHECK_INTERVAL_SEC)
        while True:
            time.sleep(interval)
            try:
                self._maybe_trigger_dock_startup_recovery("background dock status recovery")
            except Exception as e:
                logger.warning("Dock startup recovery monitor failed: %s", e)

    def _maybe_trigger_dock_startup_recovery(self, reason):
        if not AUTO_RESTORE_DOCK_POSE_WHEN_CHARGING:
            return False
        if self._nav_task_active.is_set():
            return False
        if not self.docking_client:
            return False
        if self.docking_client.get_status() != "CHARGING":
            return False

        status = self._get_localization_status()
        if (
            status.get('navigation_ready')
            and status.get('config') == NAVIGATION_LOCALIZATION_CONFIG
            and not status.get('switching')
        ):
            return False
        if self._dock_startup_recovery_running.is_set():
            return True

        generation = self._bump_localization_generation()
        self._dock_startup_recovery_running.set()
        logger.warning(
            "Dock startup localization recovery triggered: %s mode=%s config=%s ready=%s",
            reason,
            status.get('mode'),
            status.get('config'),
            status.get('navigation_ready'))

        def _worker():
            try:
                self._restore_initial_pose_when_ready(generation)
            finally:
                self._dock_startup_recovery_running.clear()

        threading.Thread(
            target=_worker,
            name="DockStartupRecoveryApply",
            daemon=True).start()
        return True

    def _current_localization_generation(self):
        with self._localization_generation_lock:
            return self._localization_generation

    def _bump_localization_generation(self):
        with self._localization_generation_lock:
            self._localization_generation += 1
            return self._localization_generation

    def _mark_pose_untrusted(self, reason):
        logger.info("Pose warning kept visible/trusted: %s", reason)
        if not POSE_PERSISTENCE_ENABLED:
            return
        logger.info("Pose persistence kept enabled: %s", reason)

    def _mark_pose_trusted(self, reason):
        self._pose_trusted.set()
        if not POSE_PERSISTENCE_ENABLED:
            logger.info("Pose trusted for navigation (persistence off): %s", reason)
            return
        self._pose_restore_done.set()
        self._pose_save_enabled.set()
        logger.info("Pose persistence enabled: %s", reason)

    def _set_localization_mode(self, mode, config):
        with self._localization_mode_lock:
            self._localization_mode = mode
            self._localization_config = config

    def _get_localization_status(self):
        with self._localization_mode_lock:
            return {
                'mode': self._localization_mode,
                'config': self._localization_config,
                'switching': self._localization_switching.is_set(),
                'navigation_ready': self._navigation_localization_ready.is_set(),
            }

    def _wait_initialpose_subscriber(self, timeout_sec):
        deadline = time.time() + max(1.0, float(timeout_sec))
        while time.time() < deadline:
            try:
                if self.navigator.count_subscribers('initialpose') > 0:
                    return True
            except Exception:
                pass
            time.sleep(0.25)
        return False

    def _switch_to_navigation_localization_if_needed(self, reason, generation=None, seed_pose=None):
        status = self._get_localization_status()
        if (
            status.get('config') == NAVIGATION_LOCALIZATION_CONFIG and
            not status.get('switching')
        ):
            self._navigation_localization_ready.set()
            self._set_localization_mode("navigation_local", NAVIGATION_LOCALIZATION_CONFIG)
            self._mark_pose_trusted(reason)
            logger.info(
                "Navigation localization config is already active after %s; keeping current Cartographer instance",
                reason)
            return True

        if (not AUTO_SWITCH_TO_NAVIGATION_LOCALIZATION
                or STARTUP_LOCALIZATION_CONFIG == NAVIGATION_LOCALIZATION_CONFIG):
            self._navigation_localization_ready.set()
            self._set_localization_mode("navigation_local", NAVIGATION_LOCALIZATION_CONFIG)
            self._mark_pose_trusted(reason)
            return True

        if generation is not None and generation != self._current_localization_generation():
            logger.info("Skipping stale localization config switch")
            return False
        if not self.navigation_manager:
            logger.warning("Navigation manager unavailable; cannot switch localization config")
            self._mark_pose_untrusted("navigation localization switch skipped: no manager")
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
                self._mark_pose_untrusted("navigation localization switch skipped: invalid pose")
                return False

            self._navigation_localization_ready.clear()
            self._localization_switching.set()
            self._set_localization_mode("switching_to_navigation_local", NAVIGATION_LOCALIZATION_CONFIG)
            logger.info(
                "Switching Cartographer from %s to %s after %s, seed pose x=%.3f y=%.3f yaw=%.3f",
                STARTUP_LOCALIZATION_CONFIG, NAVIGATION_LOCALIZATION_CONFIG, reason, x, y, theta)

            if not self.navigation_manager.switch_localization_config(NAVIGATION_LOCALIZATION_CONFIG):
                self._mark_pose_untrusted("navigation localization switch failed")
                return False

            time.sleep(max(0.0, LOCALIZATION_SWITCH_SETTLE_SEC))
            if generation is not None and generation != self._current_localization_generation():
                logger.info("Skipping stale localization seed after config switch")
                return False

            if not self._wait_initialpose_subscriber(BOOT_INITIAL_POSE_SUB_TIMEOUT_SEC):
                logger.warning("Cartographer initialpose subscriber not available after config switch")
                self._mark_pose_untrusted("navigation localization switch did not expose initialpose")
                return False

            self.navigator.setInitialPoseByPoint(x, y, theta)
            self._last_pose_health_sample = None
            if not self._wait_pose_health_after_relocalization(
                    "navigation localization switch",
                    timeout_sec=LOCALIZATION_SWITCH_READY_TIMEOUT_SEC):
                self._mark_pose_untrusted("navigation localization switch did not produce healthy TF")
                return False

            self._navigation_localization_ready.set()
            self._set_localization_mode("navigation_local", NAVIGATION_LOCALIZATION_CONFIG)
            self._mark_pose_trusted(f"navigation localization active after {reason}")
            logger.info("Navigation localization config is active: %s", NAVIGATION_LOCALIZATION_CONFIG)
            return True
        except Exception as e:
            logger.error("Failed to switch localization config: %s", e)
            self._mark_pose_untrusted(f"navigation localization switch exception: {e}")
            return False
        finally:
            self._localization_switching.clear()

    def _apply_manual_initial_pose(self, x, y, theta, generation):
        try:
            if generation is not None and generation != self._current_localization_generation():
                logger.info("Skipping stale manual initial pose request")
                return

            self._pose_restore_done.set()
            self._last_pose_health_sample = None
            status = self._get_localization_status()
            has_initialpose_subscriber = self._wait_initialpose_subscriber(timeout_sec=1.0)
            needs_localization_start = (
                status.get('config') != NAVIGATION_LOCALIZATION_CONFIG
                or not has_initialpose_subscriber
            )

            if needs_localization_start:
                if not self.navigation_manager:
                    logger.warning("Manual initial pose cannot start localization: no navigation manager")
                    self._mark_pose_untrusted("manual initial pose skipped: no navigation manager")
                    return
                self._navigation_localization_ready.clear()
                self._localization_switching.set()
                self._set_localization_mode("switching_to_navigation_local", NAVIGATION_LOCALIZATION_CONFIG)
                logger.info(
                    "Manual initial pose starts navigation localization: x=%.3f y=%.3f yaw=%.3f",
                    x, y, theta)
                if not self.navigation_manager.switch_localization_config(NAVIGATION_LOCALIZATION_CONFIG):
                    self._mark_pose_untrusted("manual initial pose localization start failed")
                    return
                time.sleep(max(0.0, LOCALIZATION_SWITCH_SETTLE_SEC))

            if generation is not None and generation != self._current_localization_generation():
                logger.info("Skipping stale manual initial pose after localization start")
                return

            if not self._wait_initialpose_subscriber(BOOT_INITIAL_POSE_SUB_TIMEOUT_SEC):
                logger.warning("Manual initial pose failed: Cartographer initialpose subscriber not available")
                self._mark_pose_untrusted("manual initial pose did not find initialpose subscriber")
                return

            self.navigator.setInitialPoseByPoint(x, y, theta)
            if not self._wait_pose_health_after_relocalization(
                    "manual initial pose",
                    timeout_sec=LOCALIZATION_SWITCH_READY_TIMEOUT_SEC):
                self._mark_pose_untrusted("manual initial pose did not produce healthy TF")
                return

            self._navigation_localization_ready.set()
            self._set_localization_mode("navigation_local", NAVIGATION_LOCALIZATION_CONFIG)
            self._mark_pose_trusted("manual initial pose received")
            self._set_manual_relocalization_required(False, "manual initial pose received")
            logger.info(
                "Manual initial pose applied: x=%.3f, y=%.3f, theta=%.3f",
                x, y, theta)
        except Exception as e:
            logger.error("Manual initial pose worker failed: %s", e)
            self._mark_pose_untrusted(f"manual initial pose exception: {e}")
        finally:
            self._localization_switching.clear()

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

    def _current_map_metadata(self):
        if not self.navigation_manager:
            return None
        map_file = self.navigation_manager.get_current_map_file()
        if not map_file:
            return None

        base = os.path.splitext(map_file)[0]
        pbstream = base + ".pbstream"
        metadata = {
            "map_file": base,
            "map_name": os.path.basename(base),
        }
        try:
            stat = os.stat(pbstream)
            metadata["pbstream_size"] = stat.st_size
            metadata["pbstream_mtime_ns"] = stat.st_mtime_ns
        except OSError:
            logger.warning("Current map pbstream is unavailable for pose metadata: %s", pbstream)
        return metadata

    def _saved_pose_matches_current_map(self, pose):
        metadata = self._current_map_metadata()
        if not metadata:
            logger.info("Cannot verify saved pose because current map metadata is unavailable")
            return False

        saved_map = os.path.splitext(str(pose.get("map_file", "")))[0]
        if saved_map != metadata.get("map_file"):
            logger.info(
                "Skipping saved pose from different map: saved=%s current=%s",
                saved_map or "<missing>",
                metadata.get("map_file"))
            return False

        if pose.get("pbstream_size") != metadata.get("pbstream_size"):
            logger.info("Skipping saved pose because map size changed")
            return False

        if pose.get("pbstream_mtime_ns") != metadata.get("pbstream_mtime_ns"):
            logger.info("Skipping saved pose because map file timestamp changed")
            return False

        return True

    def _save_pose_to_file(self, x, y, theta, source):
        if not POSE_PERSISTENCE_ENABLED:
            return
        import json
        pose_data = {
            'x': round(float(x), 4),
            'y': round(float(y), 4),
            'theta': round(self._normalize_angle(float(theta)), 4),
            'saved_at': time.strftime('%Y-%m-%d %H:%M:%S'),
            'source': source,
        }
        metadata = self._current_map_metadata()
        if metadata:
            pose_data.update(metadata)
        os.makedirs(os.path.dirname(POSE_SAVE_FILE), exist_ok=True)
        with open(POSE_SAVE_FILE, 'w') as f:
            json.dump(pose_data, f, indent=2)

    def _restore_initial_pose_when_ready(self, generation=None):
        try:
            self._startup_localization_started_at = time.time()
            self._startup_global_log_snapshot = self._cartographer_log_snapshot()
            pose = self._resolve_startup_pose()
            if pose:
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
                        self._mark_pose_untrusted("dock startup localization skipped: no navigation manager")
                        return

                    self._navigation_localization_ready.clear()
                    self._localization_switching.set()
                    logger.info(
                        "Dock startup pose resolved; starting %s before publishing fixed initial pose "
                        "x=%.3f y=%.3f yaw=%.3f",
                        NAVIGATION_LOCALIZATION_CONFIG, pose['x'], pose['y'], pose['theta'])
                    try:
                        if not self.navigation_manager.switch_localization_config(NAVIGATION_LOCALIZATION_CONFIG):
                            self._mark_pose_untrusted("dock startup navigation localization start failed")
                            return
                        self._set_localization_mode("dock_startup_navigation_local", NAVIGATION_LOCALIZATION_CONFIG)
                        time.sleep(max(0.0, LOCALIZATION_SWITCH_SETTLE_SEC))
                    finally:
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
                    return

                time.sleep(max(0.0, BOOT_INITIAL_POSE_SETTLE_SEC))
                if generation is not None and generation != self._current_localization_generation():
                    logger.info("Skipping stale pose restore request after subscriber wait")
                    return
                self.navigator.setInitialPoseByPoint(pose['x'], pose['y'], pose['theta'])
                self._save_pose_to_file(pose['x'], pose['y'], pose['theta'], source=pose.get('source', 'auto_restore'))
                self._last_pose_health_sample = None
                if self._wait_pose_health_after_relocalization("startup pose restore", timeout_sec=20.0):
                    self._switch_to_navigation_localization_if_needed(
                        "startup pose restored", generation,
                        (pose['x'], pose['y'], pose['theta']))
                else:
                    self._mark_pose_untrusted("startup pose restore did not produce healthy TF")
                return

            logger.warning(
                "Startup localization has no deterministic pose source; "
                "non-dock automatic global localization is disabled. "
                "Please set initial pose from map_edit before navigation.")
            self._mark_pose_untrusted("startup localization requires manual initial pose")
            ok, reason = self._check_pose_health()
            if ok:
                logger.info(
                    "Startup auto-restore skipped but map->base_link TF is healthy; "
                    "marking navigation localization ready.")
                self._navigation_localization_ready.set()
                self._set_localization_mode("navigation_local", NAVIGATION_LOCALIZATION_CONFIG)
            else:
                logger.warning(
                    "Navigation remains blocked until initial pose is set: %s", reason)
            return
        except Exception as e:
            logger.error(f"Failed to restore initial pose: {e}")
        finally:
            self._pose_restore_done.set()

    def _wait_startup_global_localization_ready(self, generation=None, timeout_sec=None):
        wait_timeout = BOOT_LOCALIZATION_READY_TIMEOUT_SEC if timeout_sec is None else float(timeout_sec)
        deadline = time.time() + max(1.0, wait_timeout)
        stable_start = None
        anchor_pose = None
        last_reason = "unknown"
        last_log_time = 0.0

        logger.info(
            "Startup global localization waits for stable pose: stable=%.1fs max_drift=%.2fm max_yaw=%.2frad min_origin=%.2fm",
            self.boot_global_stable_sec,
            self.boot_global_max_position_drift_m,
            self.boot_global_max_yaw_drift_rad,
            self.boot_global_min_distance_from_origin_m)

        while time.time() < deadline:
            if generation is not None and generation != self._current_localization_generation():
                logger.info("Skipping stale startup global localization wait")
                return False, "stale startup localization generation"

            ok, reason = self._check_pose_health()
            if not ok:
                stable_start = None
                anchor_pose = None
                last_reason = reason
                time.sleep(self.boot_global_sample_interval_sec)
                continue

            try:
                x, y, theta = self.navigator.getCurrentPose()
            except Exception as e:
                stable_start = None
                anchor_pose = None
                last_reason = f"current pose unavailable: {e}"
                time.sleep(self.boot_global_sample_interval_sec)
                continue

            if not all(math.isfinite(v) for v in (x, y, theta)):
                stable_start = None
                anchor_pose = None
                last_reason = "startup pose has non-finite coordinates"
                time.sleep(self.boot_global_sample_interval_sec)
                continue

            origin_distance = math.hypot(x, y)
            if (self.boot_global_min_distance_from_origin_m > 0.0
                    and origin_distance < self.boot_global_min_distance_from_origin_m):
                stable_start = None
                anchor_pose = None
                last_reason = (
                    f"startup global pose still near odom origin "
                    f"(x={x:.3f}, y={y:.3f}, yaw={theta:.3f})")
                now = time.time()
                if now - last_log_time > 5.0:
                    logger.info("%s", last_reason)
                    last_log_time = now
                time.sleep(self.boot_global_sample_interval_sec)
                continue

            now = time.time()
            if anchor_pose is None:
                anchor_pose = (x, y, theta)
                stable_start = now
                logger.info(
                    "Startup global localization candidate: x=%.3f y=%.3f yaw=%.3f",
                    x, y, theta)
                time.sleep(self.boot_global_sample_interval_sec)
                continue

            ax, ay, atheta = anchor_pose
            position_drift = self._distance_xy(x, y, ax, ay)
            yaw_drift = abs(self._normalize_angle(theta - atheta))
            if (position_drift > self.boot_global_max_position_drift_m
                    or yaw_drift > self.boot_global_max_yaw_drift_rad):
                logger.info(
                    "Startup global localization candidate reset: drift=%.3fm yaw=%.3frad pose x=%.3f y=%.3f yaw=%.3f",
                    position_drift, yaw_drift, x, y, theta)
                anchor_pose = (x, y, theta)
                stable_start = now
                last_reason = (
                    f"startup global pose not stable yet "
                    f"(drift={position_drift:.3f}m yaw={yaw_drift:.3f}rad)")
                time.sleep(self.boot_global_sample_interval_sec)
                continue

            stable_elapsed = now - stable_start
            last_reason = (
                f"startup global pose stabilizing "
                f"({stable_elapsed:.1f}/{self.boot_global_stable_sec:.1f}s)")
            if stable_elapsed >= self.boot_global_stable_sec:
                logger.info(
                    "Startup global localization stable: x=%.3f y=%.3f yaw=%.3f drift=%.3fm yaw_drift=%.3frad",
                    x, y, theta, position_drift, yaw_drift)
                return True, "startup Cartographer global localization stable"

            time.sleep(self.boot_global_sample_interval_sec)

        return False, last_reason

    def _run_startup_active_relocalization(self, generation=None, previous_reason="unknown"):
        if not self.startup_active_relocalization_enabled:
            return False
        if self.docking_client and self.docking_client.get_status() == "CHARGING":
            logger.info("Startup active relocalization skipped while docking status is CHARGING")
            return False
        if self._get_state() not in (RobotState.IDLE, RobotState.CHARGING):
            logger.info("Startup active relocalization skipped because robot state is %s", self._get_state().value)
            return False
        if (self.startup_active_relocalization_delay_sec > 0.0
                and time.time() - getattr(self, "_startup_localization_started_at", time.time())
                < self.startup_active_relocalization_delay_sec):
            logger.info("Startup active relocalization skipped before delay window: %s", previous_reason)
            return False

        angular = float(self.startup_active_relocalization_angular_speed)
        duration = float(self.startup_active_relocalization_duration_sec)
        if abs(angular) < 0.03 or duration <= 0.0:
            logger.info("Startup active relocalization disabled by angular speed/duration")
            return False

        logger.info(
            "Startup active relocalization starts: angular=%.3f rad/s duration=%.1fs reason=%s",
            angular, duration, previous_reason)
        self._startup_global_log_snapshot = self._cartographer_log_snapshot()
        started = time.time()
        try:
            while time.time() - started < duration:
                if generation is not None and generation != self._current_localization_generation():
                    logger.info("Startup active relocalization stopped by stale generation")
                    return False
                self._publish_direct_cmd(0.0, angular)
                time.sleep(0.1)
        finally:
            self._stop_direct_cmd()

        ok, reason = self._wait_startup_global_localization_ready(
            generation, timeout_sec=self.startup_active_relocalization_settle_sec)
        if ok:
            logger.info("Startup active relocalization succeeded")
            return True
        logger.warning("Startup active relocalization did not produce stable global pose: %s", reason)
        return False

    def _latest_cartographer_log(self):
        try:
            files = glob.glob(os.path.join(LOG_BASE_DIR, "log_cartographer_*.log"))
            if not files:
                return None
            return max(files, key=os.path.getmtime)
        except Exception as e:
            logger.debug("Failed to find latest Cartographer log: %s", e)
            return None

    def _cartographer_log_snapshot(self):
        path = self._latest_cartographer_log()
        if not path:
            return None
        try:
            return {'path': path, 'size': os.path.getsize(path)}
        except OSError:
            return {'path': path, 'size': 0}

    def _read_cartographer_log_since_snapshot(self, snapshot):
        path = self._latest_cartographer_log()
        if not path:
            return ""
        offset = 0
        if snapshot and snapshot.get('path') == path:
            offset = max(0, int(snapshot.get('size', 0)))
        try:
            with open(path, 'r', encoding='utf-8', errors='ignore') as f:
                f.seek(offset)
                return f.read()
        except Exception as e:
            logger.debug("Failed to read Cartographer log %s: %s", path, e)
            return ""

    def _startup_global_confidence_ok(self):
        if not self.startup_global_confidence_required:
            return True
        text = self._read_cartographer_log_since_snapshot(self._startup_global_log_snapshot)
        scores = [
            float(match.group(1))
            for match in re.finditer(r"matches \(global constraint\).*?score ([0-9.]+)%", text)
        ]
        count = len(scores)
        best = max(scores) if scores else 0.0
        ok = (
            count >= self.startup_global_min_constraint_count
            and best >= self.startup_global_min_constraint_score
        )
        if ok:
            logger.info(
                "Startup global localization confidence accepted: count=%d best=%.1f%% min_count=%d min_score=%.1f%%",
                count, best, self.startup_global_min_constraint_count,
                self.startup_global_min_constraint_score)
            return True
        logger.warning(
            "Startup global localization confidence rejected: count=%d best=%.1f%% min_count=%d min_score=%.1f%%",
            count, best, self.startup_global_min_constraint_count,
            self.startup_global_min_constraint_score)
        return False

    def _resolve_startup_pose(self):
        import json

        if (AUTO_RESTORE_HOME_POSE_WHEN_CHARGING or AUTO_RESTORE_DOCK_POSE_WHEN_CHARGING) and self.docking_client:
            docking_deadline = time.time() + STARTUP_DOCKING_STATUS_TIMEOUT
            last_status = None
            while time.time() < docking_deadline:
                last_status = self.docking_client.get_status()
                if last_status == "CHARGING":
                    home_pose = self._load_home_pose_from_current_map()
                    pose = self._dock_startup_pose_from_home_pose(home_pose)
                    if pose:
                        logger.info(
                            "Startup localization uses dock pose because docking status is CHARGING: "
                            "x=%.3f, y=%.3f, theta=%.3f, source=%s",
                            pose['x'], pose['y'], pose['theta'], pose.get('source', 'unknown'))
                        return pose
                    logger.warning("Docking status is CHARGING but current map home pose tag_0 was not found")
                    break
                if last_status == "FAILED":
                    break
                time.sleep(0.5)

            if last_status is None:
                logger.info("Docking status unavailable during startup pose resolution")

        if AUTO_RESTORE_LAST_POSE:
            if not os.path.exists(POSE_SAVE_FILE):
                logger.info("No saved last_known_pose.json file, skipping saved-pose auto-restore")
                return None
            with open(POSE_SAVE_FILE, 'r') as f:
                pose = json.load(f)
            if not self._saved_pose_matches_current_map(pose):
                logger.info("Saved pose is not valid for current map; manual initial pose is required")
                return None
            logger.info(
                "Auto-restoring last known pose: x=%s, y=%s, theta=%s (saved at %s)",
                pose['x'], pose['y'], pose['theta'], pose.get('saved_at', '?'))
            return {
                'x': float(pose['x']),
                'y': float(pose['y']),
                'theta': self._normalize_angle(float(pose['theta'])),
                'source': 'last_known_pose',
            }

        if AUTO_LOCALIZE_ON_BOOT:
            logger.info(
                "Startup localization waits for Cartographer live TF; not publishing tag_0 as an initial pose")

        return None

    def _dock_startup_pose_from_home_pose(self, home_pose):
        if not home_pose:
            return None
        x = float(home_pose['x'])
        y = float(home_pose['y'])
        theta = self._normalize_angle(float(home_pose.get('theta', 0.0)))
        source = home_pose.get('source', 'home_pose')

        if AUTO_RESTORE_DOCK_POSE_WHEN_CHARGING:
            dock_theta = self._normalize_angle(theta + (math.pi if STARTUP_DOCK_REVERSE_YAW else 0.0))
            forward = float(STARTUP_DOCK_FORWARD_OFFSET)
            lateral = float(STARTUP_DOCK_LATERAL_OFFSET)
            dock_x = x + math.cos(dock_theta) * forward - math.sin(dock_theta) * lateral
            dock_y = y + math.sin(dock_theta) * forward + math.cos(dock_theta) * lateral
            return {
                'x': dock_x,
                'y': dock_y,
                'theta': dock_theta,
                'source': f'dock_pose_from_{source}',
            }

        return {
            'x': x,
            'y': y,
            'theta': theta,
            'source': source,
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

    def _setup_static_map_subscription(self):
        """设置静态地图订阅，用于可达性检测"""
        from nav_msgs.msg import OccupancyGrid
        from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
        
        # 使用 transient local QoS 以获取静态地图
        qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE
        )
        
        self.navigator.create_subscription(
            OccupancyGrid,
            '/map',
            self._static_map_callback,
            qos
        )
        logger.info("Subscribed to /map topic for static map reachability checking")

    def _setup_motion_state_subscriptions(self):
        self.navigator.create_subscription(Twist, '/cmd_vel', self._cmd_vel_callback, 10)
        self.navigator.create_subscription(String, '/alarm_state', self._alarm_state_callback, 10)
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        wheel_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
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

    def _setup_scan_subscription(self):
        from rclpy.qos import qos_profile_sensor_data
        self.navigator.create_subscription(
            LaserScan,
            '/scan',
            self._scan_callback,
            qos_profile_sensor_data
        )
        logger.info("Subscribed to /scan for stuck recovery side-clearance decisions")

    def _scan_callback(self, msg):
        with self._scan_lock:
            self._last_scan = msg
            self._last_scan_time = time.time()

    def _cmd_vel_callback(self, msg):
        linear = float(msg.linear.x)
        angular = float(msg.angular.z)
        if abs(linear) < 0.003 and abs(angular) < 0.01:
            return
        with self._motion_lock:
            self._last_cmd_vel_time = time.time()
            self._last_cmd_vel = (linear, angular)

    def _alarm_state_callback(self, msg):
        try:
            data = json.loads(msg.data)
            raw_value = int(data.get("charge_state", {}).get("value"))
        except (TypeError, ValueError, json.JSONDecodeError):
            return
        if raw_value == -1:
            return
        if raw_value not in (0, 1):
            logger.warning("Ignoring unknown charge_state value from /alarm_state: %s", raw_value)
            return
        with self._charge_signal_lock:
            self._charge_signal_active = (raw_value == 0)
            self._charge_signal_time = time.time()

    def _is_charge_signal_active(self):
        with self._charge_signal_lock:
            return self._charge_signal_active is True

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
            Log,
            '/rosout',
            self._rosout_callback,
            10
        )
        logger.info("Subscribed to /rosout for log penetration")

    def _rosout_callback(self, msg):
        """日志过滤逻辑"""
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

    def _static_map_callback(self, msg):
        """静态地图回调函数"""
        try:
            with self._static_map_lock:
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
                logger.info(f"Static map received: {msg.info.width}x{msg.info.height}, resolution={msg.info.resolution}")
        except Exception as e:
            logger.error(f"Error processing static map: {e}")

    def _global_ros_spin(self):
        """替代 DockingClient 里的独立 spin，统一由一个执行器管理"""
        try:
            logger.info("Global ROS Executor started.")
            self.executor.spin()
        except Exception as e:
            logger.error(f"Global Executor error: {e}")

    # --- Bag 录制与清理逻辑 ---

    def _start_bag_record(self, task_label="task", topics=None):
        """启动 ROS2 Bag 录制进程"""
        self._cleanup_old_bags()
        if self.bag_process is not None:
            return

        timestamp = time.strftime("%Y%m%d_%H%M%S")
        bag_name = f"bag_{task_label}_{timestamp}"
        bag_path = os.path.join(BAG_BASE_DIR, bag_name)

        if topics and isinstance(topics, list):
            # 使用指定的话题
            # cmd = ["ros2", "bag", "record", "-s", "mcap", "-o", bag_path] + topics
            cmd = ["ros2", "bag", "record", "-o", bag_path] + topics
        else:
            # 录制核心话题，避免录制所有话题导致磁盘溢出
            cmd = ["ros2", "bag", "record", "-o", bag_path,
                   "/scan", "/tf", "/tf_static", "/cmd_vel", "/map", "/odom",
                   "/wheel_odom", "/foot_state", "/imu/data_raw", "/plan", "/task_goal"]
        
        try:
            logger.info(f"Starting bag recording: {bag_name} with topics: {topics if topics else 'default'}")
            # 使用 os.setsid 开启进程组，方便后续完整销毁
            self.bag_process = subprocess.Popen(cmd, preexec_fn=os.setsid, stdout=subprocess.DEVNULL)
        except Exception as e:
            logger.error(f"Failed to start bag recording: {e}")

    def _stop_bag_record(self):
        """停止录制并清理句柄"""
        if self.bag_process:
            logger.info("Stopping bag recording...")
            try:
                # 发送 SIGINT (Ctrl+C) 确保 bag 文件正确关闭索引
                os.killpg(os.getpgid(self.bag_process.pid), signal.SIGINT)
                self.bag_process.wait(timeout=5.0)
            except Exception as e:
                logger.error(f"Force killing bag process: {e}")
                self.bag_process.kill()
            finally:
                self.bag_process = None

    def _cleanup_old_bags(self):
        """检查目录下的文件夹数量，删除最早的记录"""
        try:
            dirs = [os.path.join(BAG_BASE_DIR, d) for d in os.listdir(BAG_BASE_DIR)]
            # 只处理文件夹（ros2 bag 默认生成文件夹）
            bag_dirs = [d for d in dirs if os.path.isdir(d)]
            bag_dirs.sort(key=os.path.getmtime)

            if len(bag_dirs) >= MAX_BAG_KEEP:
                num_to_delete = len(bag_dirs) - MAX_BAG_KEEP + 1
                for i in range(num_to_delete):
                    logger.info(f"Cleaning up old bag: {bag_dirs[i]}")
                    shutil.rmtree(bag_dirs[i])
        except Exception as e:
            logger.error(f"Cleanup old bags failed: {e}")

    # --- 状态与任务管理 ---

    def _set_navigation_phase(self, phase):
        with self._navigation_status_lock:
            self._navigation_phase = phase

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

    def _ensure_undocked(self):
        """Leave the dock before navigation and confirm status stays non-CHARGING."""
        if not self.docking_client:
            return True

        max_attempts = max(1, LEAVE_CHARGER_MAX_ATTEMPTS)
        wait_sec = max(5.0, LEAVE_CHARGER_WAIT_SEC)
        stable_sec = max(0.5, LEAVE_CHARGER_STABLE_SEC)

        for attempt in range(1, max_attempts + 1):
            docking_status = self.docking_client.get_status()
            charge_signal_active = self._is_charge_signal_active()
            if not charge_signal_active and docking_status not in ("CHARGING", "LEAVE_CHARGER"):
                return True

            logger.info(
                "检测到正在充电，开始执行离开程序 (%d/%d)...",
                attempt, max_attempts)
            self._leaving_charger_display_until = time.time() + max(0.0, LEAVE_CHARGER_DISPLAY_SEC)
            self._set_state(RobotState.LEAVING_CHARGER)
            self.docking_client.leave_charger()

            deadline = time.time() + wait_sec
            stable_since = None
            while time.time() < deadline:
                docking_status = self.docking_client.get_status()
                charge_signal_active = self._is_charge_signal_active()
                if charge_signal_active or docking_status in ("CHARGING", "LEAVE_CHARGER"):
                    stable_since = None
                else:
                    if stable_since is None:
                        stable_since = time.time()
                    elif time.time() - stable_since >= stable_sec:
                        logger.info("已成功离开充电桩")
                        return True
                time.sleep(0.2)

            logger.warning(
                "离开充电桩 attempt %d/%d 未完成 (status=%s)",
                attempt, max_attempts, self.docking_client.get_status())

        logger.error("离开充电桩超时")
        return False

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

    def _enforce_pose_health_or_lock(self, context):
        if self._localization_switching.is_set() or not self._navigation_localization_ready.is_set():
            self._maybe_trigger_dock_startup_recovery(context)
            status = self._get_localization_status()
            logger.warning(
                "Navigation request blocked until localization config is ready: %s mode=%s config=%s",
                context, status.get('mode'), status.get('config'))
            return False
        ok, reason = self._check_pose_health()
        if ok:
            return True
        msg = f"{context}: {reason}"
        self._mark_pose_untrusted(msg)
        logger.warning("Pose health check blocked navigation request: %s", msg)
        return False

    def _auto_relocalize(self, context, reason):
        msg = f"{context}: {reason}"
        self._mark_pose_untrusted(msg)
        logger.warning("Auto relocalization triggered: %s", msg)
        try:
            pose = self._resolve_startup_pose()
            if not pose:
                logger.error("Auto relocalization failed: no startup pose source")
                return False
            x = float(pose['x'])
            y = float(pose['y'])
            theta = self._normalize_angle(float(pose['theta']))
            self.navigator.setInitialPoseByPoint(x, y, theta)
            self._save_pose_to_file(x, y, theta, source=f"auto_relocalization:{context}")
            self._mark_pose_trusted(f"auto relocalization applied ({context})")
            self._last_pose_health_sample = None
            logger.info(
                "Auto relocalization applied: x=%.3f, y=%.3f, theta=%.3f, source=%s",
                x, y, theta, pose.get('source', 'unknown'))
            return True
        except Exception as e:
            logger.error("Auto relocalization exception (%s): %s", context, e)
            return False

    def _wait_pose_health_after_relocalization(self, context, timeout_sec=8.0):
        deadline = time.time() + max(1.0, float(timeout_sec))
        last_reason = "unknown"
        while time.time() < deadline:
            ok, reason = self._check_pose_health()
            if ok:
                return True
            last_reason = reason
            time.sleep(0.25)
        logger.warning("Pose health not recovered after auto relocalization (%s): %s", context, last_reason)
        return False

    def _recover_from_pose_drift(self, context):
        ok, reason = self._check_pose_health()
        if ok:
            return True
        msg = f"{context}: {reason}"
        self.navigator.cancelTask()
        self._mark_pose_untrusted(msg)
        logger.warning("Navigation cancelled because localization is unhealthy: %s", msg)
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

    def _snapshot_odom_map_baseline(self):
        wheel_pose = self._get_latest_wheel_pose()
        try:
            mx, my, myaw = self.navigator.getCurrentPose()
            map_pose = (float(mx), float(my), float(myaw))
        except Exception:
            map_pose = None
        return {'wheel': wheel_pose, 'map': map_pose, 'time': time.time()}

    def _wheel_map_divergence(self, baseline):
        if not baseline or baseline.get('wheel') is None or baseline.get('map') is None:
            return 0.0, None, 0.0
        wheel_pose = self._get_latest_wheel_pose()
        if wheel_pose is None:
            return 0.0, None, 0.0
        wx0, wy0, wyaw0 = baseline['wheel']
        mx0, my0, myaw0 = baseline['map']
        wx, wy, wyaw = wheel_pose
        try:
            mx, my, myaw = self.navigator.getCurrentPose()
            mx, my, myaw = float(mx), float(my), float(myaw)
        except Exception:
            return 0.0, None, 0.0
        wheel_travel = self._distance_xy(wx0, wy0, wx, wy)
        expected_mx = mx0 + (wx - wx0)
        expected_my = my0 + (wy - wy0)
        expected_myaw = self._normalize_angle(myaw0 + (wyaw - wyaw0))
        divergence = self._distance_xy(mx, my, expected_mx, expected_my)
        return divergence, (expected_mx, expected_my, expected_myaw), wheel_travel

    def _maybe_correct_map_pose_from_wheel_odom(self, context, baseline):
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
            logger.warning("%s: wheel/map fusion skipped (no initialpose subscriber)", context)
            return False
        ex, ey, etheta = expected_pose
        logger.warning(
            "%s: correcting map pose from wheel odom (divergence=%.2fm wheel_travel=%.2fm) "
            "-> (%.2f, %.2f, %.2f)",
            context, divergence, wheel_travel, ex, ey, etheta)
        self.navigator.setInitialPoseByPoint(ex, ey, etheta)
        self._last_odom_map_fusion_time = now
        self._last_pose_health_sample = None
        time.sleep(0.8)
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

    def _prepare_queue_waypoints(self, queue_request):
        if isinstance(queue_request, dict):
            raw_waypoints = queue_request.get('waypoints') or queue_request.get('pose') or []
            home_pose = queue_request.get('home_pose')
        else:
            raw_waypoints = queue_request
            home_pose = None

        if not raw_waypoints:
            return []

        current_x, current_y, current_theta = self.navigator.getCurrentPose()
        home_x = home_y = home_theta = None
        if isinstance(home_pose, dict):
            try:
                home_x = float(home_pose['x'])
                home_y = float(home_pose['y'])
                home_theta = self._normalize_angle(float(home_pose.get('theta', 0.0)))
            except (KeyError, TypeError, ValueError):
                logger.warning("Ignoring malformed home_pose in queue request: %s", home_pose)
                home_x = home_y = home_theta = None

        prepared = []
        skipped_home = []
        for waypoint in raw_waypoints:
            if isinstance(waypoint, dict):
                x = float(waypoint['x'])
                y = float(waypoint['y'])
                theta = self._normalize_angle(float(waypoint.get('theta', 0.0)))
                tag = waypoint.get('tag')
            else:
                x, y, theta = waypoint
                x = float(x)
                y = float(y)
                theta = self._normalize_angle(float(theta))
                tag = None

            if self._is_home_tag(tag):
                if home_x is None:
                    home_x = x
                    home_y = y
                    home_theta = theta
                skipped_home.append(f"{tag}@({x:.2f}, {y:.2f})")
                continue

            if home_x is not None and self._distance_xy(x, y, home_x, home_y) <= self.queue_departure_min_distance:
                skipped_home.append(f"home_pose@({x:.2f}, {y:.2f})")
                continue

            prepared.append({'x': x, 'y': y, 'theta': theta, 'tag': tag})

        if skipped_home:
            logger.info("Dropping home waypoint(s) from queue request: %s", ", ".join(skipped_home))

        matching_indices = []
        for idx, waypoint in enumerate(prepared):
            dist = self._distance_xy(current_x, current_y, waypoint['x'], waypoint['y'])
            if dist <= self.queue_start_skip_distance:
                matching_indices.append((idx, dist, waypoint.get('tag')))

        if matching_indices:
            closest_idx, closest_dist, closest_tag = min(matching_indices, key=lambda item: item[1])
            if len(prepared) == 1:
                logger.info(
                    "Queue navigation skipped because the only waypoint is already at the robot: %s (d=%.2f)",
                    closest_tag or "__unnamed__", closest_dist
                )
                return []

            if closest_idx > 0 or closest_idx == len(prepared) - 1:
                prepared = prepared[closest_idx + 1:] + prepared[:closest_idx]
                logger.info(
                    "Rotating queue to start after current waypoint %s at index %d (d=%.2f); remaining=%d",
                    closest_tag or "__unnamed__", closest_idx, closest_dist, len(prepared)
                )

        skipped = []
        while prepared:
            first_wp = prepared[0]
            dist = self._distance_xy(current_x, current_y, first_wp['x'], first_wp['y'])
            if dist > self.queue_start_skip_distance:
                break
            skipped.append((first_wp['x'], first_wp['y'], dist))
            prepared.pop(0)

        if skipped:
            logger.info(
                "Skipping %d leading queue waypoint(s) already near the robot: %s",
                len(skipped),
                ", ".join(f"({x:.2f}, {y:.2f}, d={d:.2f})" for x, y, d in skipped)
            )

        if not prepared:
            return []

        near_home = False
        if home_x is not None:
            home_dist = self._distance_xy(current_x, current_y, home_x, home_y)
            home_yaw_error = abs(self._normalize_angle(current_theta - home_theta)) if home_theta is not None else 0.0
            near_home = (
                home_dist <= self.queue_home_proximity_distance and
                home_yaw_error <= self.queue_home_yaw_tolerance
            )
            if home_dist <= self.queue_home_proximity_distance and not near_home:
                logger.info(
                    "Queue departure waypoint skipped near home because heading differs: "
                    "dist=%.2f m, yaw_error=%.2f rad",
                    home_dist, home_yaw_error
                )
        if near_home and self.queue_departure_enabled:
            exit_heading = self._normalize_angle(home_theta + math.pi) if home_theta is not None else current_theta
            exit_x = current_x + math.cos(exit_heading) * self.queue_departure_distance
            exit_y = current_y + math.sin(exit_heading) * self.queue_departure_distance
            first_heading = self._segment_heading(current_x, current_y, prepared[0]['x'], prepared[0]['y'], exit_heading)
            first_dist = self._distance_xy(current_x, current_y, prepared[0]['x'], prepared[0]['y'])
            needs_departure = (
                abs(self._normalize_angle(first_heading - exit_heading)) > 0.35 or
                first_dist > self.queue_departure_distance + 0.05
            )
            if needs_departure:
                prepared.insert(0, {
                    'x': exit_x,
                    'y': exit_y,
                    'theta': exit_heading,
                    'tag': '__queue_departure__',
                })
                logger.info(
                    "Inserted queue departure waypoint near home pose: current=(%.2f, %.2f, %.2f), exit=(%.2f, %.2f, %.2f)",
                    current_x, current_y, current_theta, exit_x, exit_y, exit_heading
                )
        elif near_home:
            logger.info("Queue departure waypoint disabled near home; starting directly toward first real waypoint.")

        if home_x is not None:
            final_waypoint = prepared[-1]
            if self._distance_xy(final_waypoint['x'], final_waypoint['y'], home_x, home_y) > self.queue_departure_min_distance:
                prepared.append({
                    'x': home_x,
                    'y': home_y,
                    'theta': home_theta if home_theta is not None else final_waypoint['theta'],
                    'tag': 'tag_0',
                })
                logger.info(
                    "Appended home pose tag_0 as final queue destination: home=(%.2f, %.2f, %.2f), total_goals=%d",
                    home_x, home_y, home_theta if home_theta is not None else 0.0, len(prepared)
                )

        # Each tag's stored yaw is part of its task pose and completion check.
        # Route heading may guide travel, but must not replace that required yaw.
        return prepared

    def _maybe_refine_queue_final_pose(self, final_goal):
        if not final_goal:
            return

        target_x, target_y, target_theta = final_goal
        current_x, current_y, current_theta = self.navigator.getCurrentPose()
        dist_error = self._distance_xy(current_x, current_y, target_x, target_y)
        yaw_error = abs(self._normalize_angle(target_theta - current_theta))

        if dist_error <= self.queue_final_refine_distance and yaw_error <= self.queue_final_refine_yaw_error:
            logger.info(
                "Skipping queue final pose refinement because final error is already small: "
                "dist=%.3f m, yaw=%.3f rad",
                dist_error, yaw_error
            )
            return

        logger.info(
            "Queue final pose refinement triggered: current=(%.2f, %.2f, %.2f), "
            "target=(%.2f, %.2f, %.2f), error=(%.3f m, %.3f rad)",
            current_x, current_y, current_theta,
            target_x, target_y, target_theta,
            dist_error, yaw_error
        )
        self.navigator.goToPoseByPoint(target_x, target_y, target_theta)

        while not self.navigator.isTaskComplete():
            if self._get_state() == RobotState.CANCELLING:
                return
            time.sleep(0.5)

        refine_result = self.navigator.getResult()
        logger.info("Queue final pose refinement finished: %s", refine_result)
        if refine_result != TaskResult.SUCCEEDED:
            logger.warning("Queue final pose refinement did not succeed: %s", refine_result)

    def _finalize_single_goal_pose(self, target_x, target_y, target_theta):
        """
        After Nav2 NavigateToPose succeeds, tighten XY first and then converge
        target yaw with low-rate cmd_vel. Nav2 Spin is disabled by default because
        its residual yaw can still exceed the tag completion tolerance.
        """
        deadline = time.time() + max(8.0, float(self.single_final_refine_timeout))
        stable_since = None

        while time.time() < deadline:
            if self._get_state() == RobotState.CANCELLING:
                self._stop_direct_cmd()
                return TaskResult.CANCELED

            x_now, y_now, theta_now = self.navigator.getCurrentPose()
            dist_now = self._distance_xy(float(x_now), float(y_now), float(target_x), float(target_y))
            yaw_now = abs(self._normalize_angle(float(target_theta) - float(theta_now)))

            if dist_now > 0.80:
                logger.error(
                    "Single goal finalize aborted: robot %.3fm from target (> 0.80m)",
                    dist_now)
                return TaskResult.FAILED

            in_xy = dist_now <= self.single_final_refine_distance
            in_yaw = yaw_now <= self.single_final_yaw_tolerance

            if in_xy and in_yaw:
                if stable_since is None:
                    stable_since = time.time()
                elif time.time() - stable_since >= SINGLE_FINAL_STABLE_HOLD_SEC:
                    logger.info(
                        "Single goal pose finalized: dist=%.3f m yaw=%.3f rad hold=%.1fs",
                        dist_now, yaw_now, SINGLE_FINAL_STABLE_HOLD_SEC)
                    return TaskResult.SUCCEEDED
                time.sleep(0.12)
                continue

            if in_xy and yaw_now > self.single_final_yaw_tolerance:
                aligned = self._direct_align_yaw(
                    float(target_theta),
                    self.single_final_yaw_tolerance,
                    min(12.0, max(4.0, yaw_now / 0.05 + 4.0)),
                    self.single_final_align_min_speed,
                    self.single_final_align_max_speed,
                    "Single goal slow yaw",
                    gain=self.single_final_direct_yaw_gain)
                x_check, y_check, theta_check = self.navigator.getCurrentPose()
                dist_check = self._distance_xy(
                    float(x_check), float(y_check), float(target_x), float(target_y))
                yaw_check = abs(self._normalize_angle(float(target_theta) - float(theta_check)))
                if dist_check <= self.single_final_refine_distance and yaw_check <= self.single_final_yaw_tolerance:
                    logger.info(
                        "Single goal accepted after yaw alignment: "
                        "dist=%.3f m yaw=%.3f rad aligned=%s",
                        dist_check, yaw_check, aligned)
                    self._stop_direct_cmd()
                    return TaskResult.SUCCEEDED
                logger.warning(
                    "Single goal yaw alignment still outside tolerance: "
                    "dist=%.3f m yaw=%.3f rad aligned=%s (tol %.3f m / %.3f rad)",
                    dist_check,
                    yaw_check,
                    aligned,
                    self.single_final_refine_distance,
                    self.single_final_yaw_tolerance)
                time.sleep(0.12)
                continue

            stable_since = None

            if not in_xy:
                logger.info(
                    "Single goal XY tighten: dist=%.3f m -> Nav2 (%.2f, %.2f) target_yaw=%.3f",
                    dist_now, target_x, target_y, float(target_theta))
                if not self.navigator.goToPoseByPoint(
                        float(target_x), float(target_y), float(target_theta)):
                    logger.warning("Single goal position-tighten goal rejected by Nav2")
                    return TaskResult.FAILED
                nav_wait = self._wait_current_task_result(
                    "single_goal_xy_finalize",
                    timeout_sec=self.single_final_nav_wait_timeout,
                    drift_recovery=True)
                if nav_wait == TaskResult.CANCELED:
                    return TaskResult.CANCELED
                if nav_wait == TaskResult.SUCCEEDED:
                    x_check, y_check, theta_check = self.navigator.getCurrentPose()
                    dist_check = self._distance_xy(
                        float(x_check), float(y_check), float(target_x), float(target_y))
                    yaw_check = abs(self._normalize_angle(float(target_theta) - float(theta_check)))
                    logger.info(
                        "Single goal finalized by Nav2 final-goal success: "
                        "dist=%.3f m yaw=%.3f rad (server tol %.3f m / %.3f rad)",
                        dist_check,
                        yaw_check,
                        self.single_final_refine_distance,
                        self.single_final_yaw_tolerance)
                    return TaskResult.SUCCEEDED
                if nav_wait != TaskResult.SUCCEEDED:
                    logger.warning(
                        "Single goal XY tighten Nav2 finished with %s; re-measuring pose",
                        nav_wait)
                time.sleep(0.15)
                continue

            if self.single_final_use_nav2_spin and yaw_now > max(
                    self.single_final_yaw_tolerance, SINGLE_FINAL_MIN_SPIN_DELTA):
                yaw_delta = self._normalize_angle(float(target_theta) - float(theta_now))
                spin_timeout = max(8.0, min(25.0, abs(yaw_delta) / 0.25 + 6.0))
                logger.info(
                    "Single goal optional Nav2 spin: delta=%.3f rad timeout=%.1fs",
                    yaw_delta, spin_timeout)
                if not self.navigator.spin(
                        spin_dist=float(yaw_delta),
                        time_allowance=int(math.ceil(spin_timeout))):
                    logger.warning("Single goal Nav2 spin rejected")
                else:
                    spin_result = self._wait_current_task_result(
                        "single_goal_spin_finalize",
                        timeout_sec=spin_timeout)
                    if spin_result == TaskResult.CANCELED:
                        return TaskResult.CANCELED
                    if spin_result != TaskResult.SUCCEEDED:
                        logger.warning("Single goal Nav2 spin result: %s", spin_result)
                time.sleep(0.15)
                continue

        x_end, y_end, t_end = self.navigator.getCurrentPose()
        d_end = self._distance_xy(float(x_end), float(y_end), float(target_x), float(target_y))
        y_end_err = abs(self._normalize_angle(float(target_theta) - float(t_end)))
        logger.warning(
            "Single goal finalize timed out after %.1fs: dist=%.3f m yaw=%.3f rad "
            "(tol %.3f m / %.3f rad)",
            float(self.single_final_refine_timeout),
            d_end,
            y_end_err,
            self.single_final_refine_distance,
            self.single_final_yaw_tolerance)
        self._stop_direct_cmd()
        return TaskResult.FAILED

    def _wait_current_task_result(self, context, timeout_sec=None, drift_recovery=True):
        start_time = time.time()
        while not self.navigator.isTaskComplete():
            if self._get_state() == RobotState.CANCELLING:
                return TaskResult.CANCELED
            if drift_recovery and not self._recover_from_pose_drift(context):
                return TaskResult.FAILED
            if timeout_sec is not None and time.time() - start_time > timeout_sec:
                logger.warning("%s timed out after %.1fs; cancelling current action.", context, timeout_sec)
                self.navigator.cancelTask()
                return TaskResult.FAILED
            time.sleep(0.5)
        return self.navigator.getResult()

    def _publish_direct_cmd(self, linear_x=0.0, angular_z=0.0):
        cmd = Twist()
        cmd.linear.x = float(linear_x)
        cmd.angular.z = float(angular_z)
        self.cmd_vel_pub.publish(cmd)

    def _stop_direct_cmd(self):
        for _ in range(3):
            self._publish_direct_cmd()
            time.sleep(0.05)

    def _direct_align_yaw(
        self,
        target_theta,
        yaw_tolerance,
        timeout_sec,
        min_speed,
        max_speed,
        label,
        gain=0.8,
    ):
        deadline = time.time() + max(1.0, float(timeout_sec))
        stable_count = 0
        last_yaw_error = None

        logger.warning(
            "%s direct yaw alignment started: target=%.3f rad tol=%.3f rad gain=%.2f",
            label,
            target_theta,
            yaw_tolerance,
            float(gain))

        while time.time() < deadline:
            if self._get_state() == RobotState.CANCELLING:
                self._stop_direct_cmd()
                return False

            _, _, current_theta = self.navigator.getCurrentPose()
            yaw_delta = self._normalize_angle(target_theta - current_theta)
            last_yaw_error = abs(yaw_delta)

            if last_yaw_error <= yaw_tolerance:
                stable_count += 1
                self._publish_direct_cmd()
                if stable_count >= 3:
                    self._stop_direct_cmd()
                    logger.info(
                        "%s direct yaw alignment verified: yaw=%.3f rad",
                        label,
                        last_yaw_error)
                    return True
                time.sleep(0.1)
                continue

            stable_count = 0
            angular = float(gain) * yaw_delta
            angular = max(
                -float(max_speed),
                min(float(max_speed), angular))
            if abs(angular) < float(min_speed):
                angular = math.copysign(float(min_speed), yaw_delta)
            self._publish_direct_cmd(0.0, angular)
            time.sleep(0.1)

        self._stop_direct_cmd()
        logger.error(
            "%s direct yaw alignment timed out: last_yaw=%.3f rad",
            label,
            last_yaw_error if last_yaw_error is not None else float('nan'))
        return False

    def _direct_align_home_yaw(self, target_theta):
        return self._direct_align_yaw(
            target_theta,
            self.home_dock_yaw_tolerance,
            self.home_dock_direct_align_timeout,
            self.home_dock_direct_align_min_speed,
            self.home_dock_direct_align_max_speed,
            "Go-home docking pose")

    def _direct_align_home_back_in_yaw(self, tag0_theta):
        back_in_theta = self._normalize_angle(float(tag0_theta) + math.pi)
        return self._direct_align_yaw(
            back_in_theta,
            self.home_dock_back_in_yaw_tolerance,
            self.home_dock_back_in_align_timeout,
            self.home_dock_back_in_align_min_speed,
            self.home_dock_back_in_align_max_speed,
            "Go-home back-in docking yaw")

    def _home_dock_pose_error(self, current_x, current_y, current_theta, target_x, target_y, target_theta):
        dx = float(current_x) - float(target_x)
        dy = float(current_y) - float(target_y)
        cos_t = math.cos(float(target_theta))
        sin_t = math.sin(float(target_theta))
        longitudinal_error = dx * cos_t + dy * sin_t
        lateral_error = -dx * sin_t + dy * cos_t
        yaw_error = abs(self._normalize_angle(float(target_theta) - float(current_theta)))
        dist_error = math.hypot(dx, dy)
        return dist_error, longitudinal_error, lateral_error, yaw_error

    def _home_dock_approach_pose(self, pose):
        target_x = float(pose['x'])
        target_y = float(pose['y'])
        target_theta = self._normalize_angle(float(pose.get('theta', 0.0)))
        distance = max(0.05, float(self.home_dock_approach_distance))
        approach_x = target_x - math.cos(target_theta) * distance
        approach_y = target_y - math.sin(target_theta) * distance

        if not self._map_bounds_contains(approach_x, approach_y):
            logger.warning(
                "Home docking virtual approach pose is outside map bounds: "
                "approach=(%.2f, %.2f, %.2f), distance=%.2f",
                approach_x, approach_y, target_theta, distance)
        return approach_x, approach_y, target_theta

    def _prepare_home_docking_pose(self, pose):
        target_x = float(pose['x'])
        target_y = float(pose['y'])
        target_theta = self._normalize_angle(float(pose.get('theta', 0.0)))
        approach_x, approach_y, approach_theta = self._home_dock_approach_pose(pose)
        attempts = self.home_dock_approach_retries + 1 if self.home_dock_approach_enabled else 1

        for attempt in range(1, attempts + 1):
            if self._get_state() == RobotState.CANCELLING:
                self.navigator.cancelTask()
                return TaskResult.CANCELED

            if self.home_dock_approach_enabled:
                logger.info(
                    "Go-home docking approach %d/%d: virtual approach=(%.2f, %.2f, %.2f), "
                    "target=(%.2f, %.2f, %.2f)",
                    attempt, attempts,
                    approach_x, approach_y, approach_theta,
                    target_x, target_y, target_theta)
                if not self.navigator.goToPoseByPoint(approach_x, approach_y, approach_theta):
                    logger.error("Go-home virtual approach goal was rejected by Nav2.")
                    return TaskResult.FAILED
                approach_result = self._wait_current_task_result(
                    f"go_home_virtual_approach_{attempt}",
                    timeout_sec=self.home_dock_approach_timeout)
                if approach_result == TaskResult.CANCELED:
                    return TaskResult.CANCELED
                if approach_result != TaskResult.SUCCEEDED:
                    logger.warning(
                        "Go-home virtual approach %d/%d did not succeed: %s",
                        attempt, attempts, approach_result)
                    if attempt >= attempts:
                        return TaskResult.FAILED
                    continue

            logger.info(
                "Go-home docking final approach %d/%d: target=(%.2f, %.2f, %.2f)",
                attempt, attempts, target_x, target_y, target_theta)
            if not self.navigator.goToPoseByPoint(target_x, target_y, target_theta):
                logger.error("Go-home docking final goal was rejected by Nav2.")
                return TaskResult.FAILED
            final_result = self._wait_current_task_result(
                f"go_home_docking_final_{attempt}",
                timeout_sec=self.home_dock_final_timeout)
            if final_result == TaskResult.CANCELED:
                return TaskResult.CANCELED
            if final_result != TaskResult.SUCCEEDED:
                logger.warning(
                    "Go-home docking final approach %d/%d did not succeed: %s",
                    attempt, attempts, final_result)
                if attempt >= attempts:
                    return TaskResult.FAILED
                continue

            if self._ensure_home_docking_pose(pose):
                return TaskResult.SUCCEEDED

            if attempt < attempts:
                logger.warning(
                    "Go-home docking pose still outside tolerance after final approach %d/%d; "
                    "returning to virtual approach and retrying.",
                    attempt, attempts)

        return TaskResult.FAILED

    def _ensure_home_docking_pose(self, pose):
        target_x = float(pose['x'])
        target_y = float(pose['y'])
        target_theta = self._normalize_angle(float(pose.get('theta', 0.0)))

        for attempt in range(self.home_dock_refine_attempts + 1):
            current_x, current_y, current_theta = self.navigator.getCurrentPose()
            dist_error, longitudinal_error, lateral_error, yaw_error = self._home_dock_pose_error(
                current_x, current_y, current_theta,
                target_x, target_y, target_theta)
            position_ok = (
                abs(lateral_error) <= self.home_dock_lateral_tolerance and
                abs(longitudinal_error) <= self.home_dock_longitudinal_tolerance
            )
            yaw_refine_allowed = (
                abs(lateral_error) <= self.home_dock_lateral_tolerance and
                dist_error <= self.home_dock_position_tolerance
            )
            if (
                position_ok and
                yaw_error <= self.home_dock_yaw_tolerance
            ):
                logger.info(
                    "Go-home docking pose verified: dist=%.3f m longitudinal=%.3f m "
                    "lateral=%.3f m yaw=%.3f rad",
                    dist_error, longitudinal_error, lateral_error, yaw_error)
                return True

            if attempt >= self.home_dock_refine_attempts:
                if yaw_refine_allowed:
                    logger.warning(
                        "Go-home docking pose Nav2 heading refinement did not reach tolerance; "
                        "falling back to direct yaw alignment: dist=%.3f m longitudinal=%.3f m "
                        "lateral=%.3f m yaw=%.3f rad",
                        dist_error,
                        longitudinal_error,
                        lateral_error,
                        yaw_error)
                    if self._direct_align_home_yaw(target_theta):
                        current_x, current_y, current_theta = self.navigator.getCurrentPose()
                        dist_error, longitudinal_error, lateral_error, yaw_error = self._home_dock_pose_error(
                            current_x, current_y, current_theta,
                            target_x, target_y, target_theta)
                        position_ok = (
                            abs(lateral_error) <= self.home_dock_lateral_tolerance and
                            abs(longitudinal_error) <= self.home_dock_longitudinal_tolerance
                        )
                        if (
                            position_ok and
                            yaw_error <= self.home_dock_yaw_tolerance
                        ):
                            logger.info(
                                "Go-home docking pose verified after direct yaw alignment: "
                                "dist=%.3f m longitudinal=%.3f m lateral=%.3f m yaw=%.3f rad",
                                dist_error, longitudinal_error, lateral_error,
                                yaw_error)
                            return True
                logger.error(
                    "Go-home docking pose is not aligned after refinement: "
                    "dist=%.3f m longitudinal=%.3f m lateral=%.3f m yaw=%.3f rad "
                    "(tol longitudinal %.3f m / lateral %.3f m / yaw %.3f rad). "
                    "Docking will not start.",
                    dist_error, longitudinal_error, lateral_error, yaw_error,
                    self.home_dock_longitudinal_tolerance,
                    self.home_dock_lateral_tolerance,
                    self.home_dock_yaw_tolerance)
                return False

            logger.warning(
                "Go-home docking pose refinement %d/%d: dist=%.3f m longitudinal=%.3f m "
                "lateral=%.3f m yaw=%.3f rad",
                attempt + 1,
                self.home_dock_refine_attempts,
                dist_error,
                longitudinal_error,
                lateral_error,
                yaw_error)

            if not position_ok:
                if not self.navigator.goToPoseByPoint(target_x, target_y, target_theta):
                    logger.error("Go-home refinement goal was rejected by Nav2.")
                    return False
                refine_result = self._wait_current_task_result(
                    "go_home_pose_refine",
                    timeout_sec=self.home_dock_refine_timeout)
                if refine_result == TaskResult.CANCELED:
                    return False
                if refine_result != TaskResult.SUCCEEDED:
                    logger.warning("Go-home pose refinement did not succeed: %s", refine_result)
                continue

            yaw_delta = self._normalize_angle(target_theta - current_theta)
            spin_timeout = max(8.0, min(self.home_dock_refine_timeout, abs(yaw_delta) / 0.25 + 6.0))
            if not self.navigator.spin(
                spin_dist=float(yaw_delta),
                time_allowance=int(math.ceil(spin_timeout))
            ):
                logger.error("Go-home heading refinement spin was rejected by Nav2.")
                return False
            spin_result = self._wait_current_task_result(
                "go_home_heading_refine",
                timeout_sec=spin_timeout)
            if spin_result == TaskResult.CANCELED:
                return False
            if spin_result != TaskResult.SUCCEEDED:
                logger.warning("Go-home heading refinement did not succeed: %s", spin_result)

        return False

    def _maybe_refine_queue_segment_pose(self, idx, total, target):
        if not self.queue_segment_refine_enabled or idx >= total:
            return TaskResult.SUCCEEDED

        target_x, target_y, target_theta = target
        current_x, current_y, current_theta = self.navigator.getCurrentPose()
        dist_error = self._distance_xy(current_x, current_y, target_x, target_y)
        yaw_error = abs(self._normalize_angle(float(target_theta) - float(current_theta)))

        if yaw_error <= self.queue_segment_refine_yaw_error:
            return TaskResult.SUCCEEDED

        if dist_error > self.queue_segment_refine_distance:
            logger.warning(
                "Queue segment %d/%d heading refinement skipped because position error is large: "
                "dist=%.3f m yaw=%.3f rad",
                idx, total, dist_error, yaw_error)
            return TaskResult.FAILED

        yaw_delta = self._normalize_angle(float(target_theta) - float(current_theta))
        spin_timeout = max(
            8.0,
            min(self.queue_segment_refine_timeout, abs(yaw_delta) / 0.25 + 6.0))
        logger.warning(
            "Queue segment %d/%d heading refinement: dist=%.3f m yaw=%.3f rad "
            "delta=%.3f rad timeout=%.1fs",
            idx, total, dist_error, yaw_error, yaw_delta, spin_timeout)

        if not self.navigator.spin(
            spin_dist=float(yaw_delta),
            time_allowance=int(math.ceil(spin_timeout))
        ):
            logger.warning("Queue segment %d/%d heading refinement spin was rejected by Nav2", idx, total)
            return TaskResult.FAILED

        spin_result = self._wait_current_task_result(
            f"queue_segment_{idx}_heading_refine",
            timeout_sec=spin_timeout)
        if spin_result != TaskResult.SUCCEEDED:
            logger.warning(
                "Queue segment %d/%d heading refinement did not succeed: %s",
                idx, total, spin_result)
            return spin_result

        _, _, refined_theta = self.navigator.getCurrentPose()
        refined_yaw_error = abs(self._normalize_angle(float(target_theta) - float(refined_theta)))
        if refined_yaw_error > self.queue_segment_refine_yaw_error:
            logger.warning(
                "Queue segment %d/%d heading refinement finished but yaw is still large: %.3f rad",
                idx, total, refined_yaw_error)
            return TaskResult.FAILED

        logger.info(
            "Queue segment %d/%d heading refined: yaw=%.3f rad",
            idx, total, refined_yaw_error)
        return TaskResult.SUCCEEDED

    def _wait_queue_segment_idle(self, idx, total):
        """Let Nav2 action status settle before sending the next queue goal."""
        if self.queue_segment_settle_sec > 0.0:
            end_time = time.time() + self.queue_segment_settle_sec
            while time.time() < end_time:
                if self._get_state() == RobotState.CANCELLING:
                    self.navigator.cancelTask()
                    return False
                time.sleep(0.1)

        deadline = time.time() + max(0.0, self.queue_segment_action_idle_timeout)
        while time.time() < deadline:
            if self._get_state() == RobotState.CANCELLING:
                self.navigator.cancelTask()
                return False
            motion = self._get_motion_snapshot()
            if not motion["nav_action_active"] and not motion["cmd_vel_active"]:
                return True
            time.sleep(0.1)

        motion = self._get_motion_snapshot()
        logger.warning(
            "Queue segment %d/%d starts while Nav2 is still settling: active=%s cmd_vel=%s",
            idx, total, motion["active_actions"], motion["cmd_vel"])
        return True

    def _queue_target_has_path(self, x, y, theta):
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.navigator.get_clock().now().to_msg()
        goal.pose.position.x = float(x)
        goal.pose.position.y = float(y)
        goal.pose.orientation.z = math.sin(float(theta) / 2.0)
        goal.pose.orientation.w = math.cos(float(theta) / 2.0)

        try:
            path = self.navigator.getPath(PoseStamped(), goal, planner_id='GridBased', use_start=False)
            return bool(path and path.poses)
        except Exception as e:
            logger.warning(
                "Queue segment path precheck failed for target (%.2f, %.2f): %s",
                float(x), float(y), e)
            return False

    def _is_queue_segment_stuck(self, baseline_pose, baseline_time, x, y, theta, target_x, target_y):
        if not self.queue_stuck_recovery_enabled:
            return False
        if self._distance_xy(float(x), float(y), float(target_x), float(target_y)) <= self.queue_stuck_goal_distance_skip:
            return False

        base_x, base_y, base_theta = baseline_pose
        moved = self._distance_xy(float(x), float(y), float(base_x), float(base_y))
        yaw_delta = abs(self._normalize_angle(float(theta) - float(base_theta)))
        if moved >= self.queue_stuck_min_move or yaw_delta >= self.queue_stuck_min_yaw:
            return False

        return time.time() - baseline_time >= self.queue_stuck_timeout

    def _queue_clearance_snapshot(self):
        with self._scan_lock:
            scan = self._last_scan
            scan_age = time.time() - self._last_scan_time

        if scan is None or scan_age > self.queue_stuck_scan_max_age:
            return None

        left_min = None
        right_min = None
        front_min = None
        valid_points = 0
        doorway_points = 0
        angle = float(scan.angle_min)
        for r in scan.ranges:
            if math.isfinite(r) and scan.range_min <= r <= scan.range_max:
                valid_points += 1
                lx = float(r) * math.cos(angle)
                ly = float(r) * math.sin(angle)
                x = (
                    self.queue_stuck_laser_offset_x
                    + self.queue_stuck_laser_cos_yaw * lx
                    - self.queue_stuck_laser_sin_yaw * ly
                )
                y = (
                    self.queue_stuck_laser_offset_y
                    + self.queue_stuck_laser_sin_yaw * lx
                    + self.queue_stuck_laser_cos_yaw * ly
                )
                if 0.10 <= x <= 1.10:
                    if 0.05 <= y <= 0.55:
                        doorway_points += 1
                        left_min = y if left_min is None else min(left_min, y)
                    elif -0.55 <= y <= -0.05:
                        doorway_points += 1
                        right_clearance = abs(y)
                        right_min = right_clearance if right_min is None else min(right_min, right_clearance)
                    elif abs(y) <= 0.18:
                        doorway_points += 1
                        front_min = x if front_min is None else min(front_min, x)
            angle += float(scan.angle_increment)

        left_for_decision = left_min
        right_for_decision = right_min
        if left_for_decision is None and right_for_decision is None:
            if front_min is not None:
                left_for_decision = front_min
                right_for_decision = front_min
        elif left_for_decision is None:
            left_for_decision = right_for_decision
        elif right_for_decision is None:
            right_for_decision = left_for_decision

        return {
            'left': left_min,
            'right': right_min,
            'front': front_min,
            'left_for_decision': left_for_decision,
            'right_for_decision': right_for_decision,
            'scan_age': scan_age,
            'valid_points': valid_points,
            'doorway_points': doorway_points,
        }

    def _queue_side_clearances(self):
        snapshot = self._queue_clearance_snapshot()
        if snapshot is None:
            return None
        left_min = snapshot['left_for_decision']
        right_min = snapshot['right_for_decision']
        if left_min is None or right_min is None:
            return None
        return left_min, right_min

    def _log_queue_doorway_diagnostic(
            self, idx, total, attempt, recovery_count, x, y, theta, target_x, target_y, target_theta,
            moved, yaw_moved, baseline_age, tag=None):
        if not self.queue_doorway_diag_enabled:
            return

        snapshot = self._queue_clearance_snapshot()
        dist_to_goal = self._distance_xy(float(x), float(y), float(target_x), float(target_y))
        target_yaw_error = abs(self._normalize_angle(float(target_theta) - float(theta)))
        left = right = front = scan_age = None
        valid_points = doorway_points = 0
        left_margin = right_margin = None
        if snapshot is not None:
            left = snapshot['left']
            right = snapshot['right']
            front = snapshot['front']
            scan_age = snapshot['scan_age']
            valid_points = snapshot['valid_points']
            doorway_points = snapshot['doorway_points']
            if left is not None:
                left_margin = left - self.queue_diag_half_width
            if right is not None:
                right_margin = right - self.queue_diag_half_width

        logger.warning(
            "QUEUE_DOORWAY_DIAG segment=%d/%d tag=%s attempt=%d recovery_next=%d/%d "
            "pose=(%.2f,%.2f,%.2f) target=(%.2f,%.2f,%.2f) dist=%.3f yaw_err=%.3f "
            "stuck_window=%.1fs moved=%.3f yaw_moved=%.3f "
            "scan_age=%s valid_pts=%d doorway_pts=%d left=%s right=%s front=%s "
            "left_margin=%s right_margin=%s half_width=%.3f",
            idx, total, tag or f"waypoint_{idx}", attempt, recovery_count,
            self.queue_stuck_max_recoveries,
            float(x), float(y), float(theta), float(target_x), float(target_y), float(target_theta),
            dist_to_goal, target_yaw_error, baseline_age, moved, yaw_moved,
            "none" if scan_age is None else f"{scan_age:.3f}",
            valid_points, doorway_points,
            "none" if left is None else f"{left:.3f}",
            "none" if right is None else f"{right:.3f}",
            "none" if front is None else f"{front:.3f}",
            "none" if left_margin is None else f"{left_margin:.3f}",
            "none" if right_margin is None else f"{right_margin:.3f}",
            self.queue_diag_half_width)

    def _log_queue_nav2_failure_diagnostic(
            self, idx, total, attempt, recovery_count, x, y, theta, target_x, target_y, target_theta,
            elapsed, result, tag=None):
        self._log_queue_doorway_diagnostic(
            idx, total, attempt, recovery_count,
            x, y, theta, target_x, target_y, target_theta,
            moved=0.0,
            yaw_moved=0.0,
            baseline_age=elapsed,
            tag=tag)
        logger.warning(
            "QUEUE_NAV2_FAILURE_RECOVERY segment=%d/%d tag=%s attempt=%d "
            "result=%s elapsed=%.1fs recovery_next=%d/%d",
            idx, total, tag or f"waypoint_{idx}", attempt, result, elapsed,
            recovery_count, self.queue_nav2_failure_max_recoveries)

    def _finalize_queue_segment_pose(self, idx, total, target_x, target_y, target_theta, tag=None):
        """
        Nav2 may report success after XY-only convergence. Hold each queue segment
        until commanded XY and yaw are both within tolerance before advancing.
        """
        if not self.queue_segment_finalize_enabled:
            return self._verify_queue_segment_arrival(
                idx, total, target_x, target_y, target_theta, tag=tag)

        self._set_navigation_phase("finalize")
        try:
            return self._finalize_queue_segment_pose_impl(
                idx, total, target_x, target_y, target_theta, tag=tag)
        finally:
            if self._nav_task_active.is_set():
                self._set_navigation_phase("nav2")

    def _finalize_queue_segment_pose_impl(self, idx, total, target_x, target_y, target_theta, tag=None):
        tag_label = tag or f"segment_{idx}"
        deadline = time.time() + self.queue_segment_final_timeout
        stable_since = None

        while time.time() < deadline:
            if self._get_state() == RobotState.CANCELLING:
                self._stop_direct_cmd()
                return TaskResult.CANCELED

            x_now, y_now, theta_now = self.navigator.getCurrentPose()
            dist_now = self._distance_xy(
                float(x_now), float(y_now), float(target_x), float(target_y))
            yaw_now = abs(self._normalize_angle(float(target_theta) - float(theta_now)))

            if dist_now > self.queue_segment_xy_fail_tolerance:
                logger.error(
                    "Queue segment %d/%d finalize aborted: robot %.2fm from %s "
                    "(tol %.2fm); localization may have drifted",
                    idx, total, dist_now, tag_label, self.queue_segment_xy_fail_tolerance)
                self._mark_pose_untrusted(
                    f"queue_segment_{idx}_finalize_xy: {dist_now:.2f}m from {tag_label}")
                return TaskResult.FAILED

            in_xy = dist_now <= self.queue_segment_arrival_tolerance
            in_yaw = yaw_now <= self.queue_segment_final_yaw_tolerance

            if in_xy and in_yaw:
                if stable_since is None:
                    stable_since = time.time()
                elif time.time() - stable_since >= self.queue_segment_final_stable_hold:
                    logger.info(
                        "Queue segment %d/%d %s finalized: dist=%.3f m yaw=%.3f rad hold=%.1fs",
                        idx, total, tag_label, dist_now, yaw_now,
                        self.queue_segment_final_stable_hold)
                    self._stop_direct_cmd()
                    return TaskResult.SUCCEEDED
                time.sleep(0.12)
                continue

            if in_xy and yaw_now > self.queue_segment_final_yaw_tolerance:
                aligned = self._direct_align_yaw(
                    float(target_theta),
                    self.queue_segment_final_yaw_tolerance,
                    min(10.0, max(4.0, yaw_now / 0.05 + 3.0)),
                    self.single_final_align_min_speed,
                    self.single_final_align_max_speed,
                    f"Queue segment {idx}/{total} {tag_label} yaw",
                    gain=self.single_final_direct_yaw_gain)
                x_check, y_check, theta_check = self.navigator.getCurrentPose()
                dist_check = self._distance_xy(
                    float(x_check), float(y_check), float(target_x), float(target_y))
                yaw_check = abs(self._normalize_angle(float(target_theta) - float(theta_check)))
                if (
                    dist_check <= self.queue_segment_arrival_tolerance and
                    yaw_check <= self.queue_segment_final_yaw_tolerance and
                    aligned
                ):
                    logger.info(
                        "Queue segment %d/%d %s accepted after yaw alignment: "
                        "dist=%.3f m yaw=%.3f rad",
                        idx, total, tag_label, dist_check, yaw_check)
                    self._stop_direct_cmd()
                    return TaskResult.SUCCEEDED
                logger.warning(
                    "Queue segment %d/%d %s yaw alignment still outside tolerance: "
                    "dist=%.3f m yaw=%.3f rad aligned=%s (tol %.3f m / %.3f rad)",
                    idx, total, tag_label, dist_check, yaw_check, aligned,
                    self.queue_segment_arrival_tolerance,
                    self.queue_segment_final_yaw_tolerance)
                time.sleep(0.12)
                continue

            stable_since = None

            if not in_xy:
                logger.info(
                    "Queue segment %d/%d %s XY tighten: dist=%.3f m -> (%.2f, %.2f) target_yaw=%.3f",
                    idx, total, tag_label, dist_now, float(target_x), float(target_y),
                    float(target_theta))
                if not self.navigator.goToPoseByPoint(
                        float(target_x), float(target_y), float(target_theta)):
                    logger.warning(
                        "Queue segment %d/%d %s position-tighten goal rejected by Nav2",
                        idx, total, tag_label)
                    return TaskResult.FAILED
                nav_wait = self._wait_current_task_result(
                    f"queue_segment_{idx}_xy_finalize",
                    timeout_sec=self.single_final_nav_wait_timeout,
                    drift_recovery=True)
                if nav_wait == TaskResult.CANCELED:
                    return TaskResult.CANCELED
                if nav_wait != TaskResult.SUCCEEDED:
                    logger.warning(
                        "Queue segment %d/%d %s XY tighten finished with %s",
                        idx, total, tag_label, nav_wait)
                time.sleep(0.15)
                continue

            align_budget = min(
                18.0,
                max(4.0, deadline - time.time(), yaw_now / 0.05 + 4.0))
            self._direct_align_yaw(
                float(target_theta),
                self.queue_segment_final_yaw_tolerance,
                align_budget,
                self.single_final_align_min_speed,
                self.single_final_align_max_speed,
                f"Queue segment {idx}/{total} {tag_label} yaw",
                gain=self.single_final_direct_yaw_gain)
            time.sleep(0.12)

        x_end, y_end, t_end = self.navigator.getCurrentPose()
        dist_end = self._distance_xy(
            float(x_end), float(y_end), float(target_x), float(target_y))
        yaw_end = abs(self._normalize_angle(float(target_theta) - float(t_end)))
        self._stop_direct_cmd()
        logger.warning(
            "Queue segment %d/%d %s finalize timed out: dist=%.3f m yaw=%.3f rad "
            "(tol %.3f m / %.3f rad)",
            idx, total, tag_label, dist_end, yaw_end,
            self.queue_segment_arrival_tolerance,
            self.queue_segment_final_yaw_tolerance)
        if (
            dist_end <= self.queue_segment_arrival_tolerance and
            yaw_end <= self.queue_segment_final_yaw_tolerance
        ):
            return TaskResult.SUCCEEDED
        if dist_end <= self.queue_segment_arrival_tolerance:
            logger.error(
                "Queue segment %d/%d %s finalize timed out with XY ok but yaw wrong: "
                "dist=%.3fm yaw=%.3frad (tol %.3frad)",
                idx, total, tag_label, dist_end, yaw_end,
                self.queue_segment_final_yaw_tolerance)
        if dist_end > self.queue_segment_xy_fail_tolerance:
            self._mark_pose_untrusted(
                f"queue_segment_{idx}_finalize_timeout: {dist_end:.2f}m from {tag_label}")
        return TaskResult.FAILED

    def _verify_queue_segment_arrival(self, idx, total, target_x, target_y, target_theta, tag=None):
        """Nav2 may succeed while map pose is far from the commanded tag pose."""
        try:
            x_now, y_now, theta_now = self.navigator.getCurrentPose()
        except Exception as e:
            logger.error(
                "Queue segment %d/%d arrival check failed to read pose: %s",
                idx, total, e)
            return TaskResult.FAILED

        dist = self._distance_xy(x_now, y_now, float(target_x), float(target_y))
        yaw_err = abs(self._normalize_angle(float(target_theta) - float(theta_now)))
        tag_label = tag or f"segment_{idx}"
        if (
            dist <= self.queue_segment_arrival_tolerance and
            yaw_err <= self.queue_segment_final_yaw_tolerance
        ):
            return TaskResult.SUCCEEDED

        logger.error(
            "Queue segment %d/%d Nav2 reported success but robot pose mismatches "
            "tag %s (%.2f, %.2f, %.2f): actual=(%.2f, %.2f, %.2f) "
            "error=(dist=%.2fm yaw=%.2frad tol=%.2fm/%.2frad)",
            idx, total, tag_label, float(target_x), float(target_y), float(target_theta),
            x_now, y_now, theta_now, dist, yaw_err,
            self.queue_segment_arrival_tolerance, self.queue_segment_final_yaw_tolerance)
        self._mark_pose_untrusted(
            f"queue_segment_{idx}_arrival_mismatch: {dist:.2f}m yaw={yaw_err:.2f}rad from {tag_label}")
        return TaskResult.FAILED

    def _wait_for_queue_recovery_scan(self, after_time, timeout=0.8):
        deadline = time.time() + max(0.0, timeout)
        while time.time() < deadline:
            with self._scan_lock:
                scan_time = self._last_scan_time
            if scan_time >= after_time:
                return True
            time.sleep(0.05)
        return False

    def _queue_recovery_spin_delta(self, recovery_count):
        spin_dist = self.queue_stuck_post_backup_spin_dist or self.queue_stuck_spin_dist
        if spin_dist <= 0.0:
            return 0.0, "disabled"

        clearances = self._queue_side_clearances()
        if clearances is None:
            sign = -1.0 if recovery_count % 2 else 1.0
            return sign * spin_dist, "scan unavailable; alternating"

        left_min, right_min = clearances
        if left_min is not None and right_min is not None:
            if left_min + self.queue_stuck_side_clearance_deadband < right_min:
                return -spin_dist, f"left closer ({left_min:.2f}m < {right_min:.2f}m)"
            if right_min + self.queue_stuck_side_clearance_deadband < left_min:
                return spin_dist, f"right closer ({right_min:.2f}m < {left_min:.2f}m)"

        if left_min is not None and right_min is None:
            return -spin_dist, f"left side obstacle only ({left_min:.2f}m)"
        if right_min is not None and left_min is None:
            return spin_dist, f"right side obstacle only ({right_min:.2f}m)"

        sign = -1.0 if recovery_count % 2 else 1.0
        return sign * spin_dist, f"side clearances balanced (left={left_min:.2f}m right={right_min:.2f}m); alternating"

    def _queue_snapshot_is_doorway_open(self, snapshot):
        if snapshot is None:
            return False, "scan unavailable"
        left = snapshot.get('left')
        right = snapshot.get('right')
        front = snapshot.get('front')
        if left is None or right is None:
            return False, "missing two-sided doorway returns"
        if left < self.queue_doorway_centering_min_side:
            return False, f"left side too close ({left:.2f}m)"
        if right < self.queue_doorway_centering_min_side:
            return False, f"right side too close ({right:.2f}m)"
        if front is not None and front < self.queue_doorway_centering_min_front:
            return False, f"front blocked ({front:.2f}m)"
        return True, f"left={left:.2f}m right={right:.2f}m front={'none' if front is None else f'{front:.2f}m'}"

    def _run_queue_doorway_centering_assist(
            self, idx, total, attempt, assist_count, target_x, target_y, target_theta, tag=None):
        if not self.queue_doorway_centering_enabled:
            return False

        snapshot = self._queue_clearance_snapshot()
        open_enough, reason = self._queue_snapshot_is_doorway_open(snapshot)
        if not open_enough:
            logger.info(
                "Queue segment %d/%d doorway centering skipped: %s",
                idx, total, reason)
            return False

        tag_label = tag or f"waypoint_{idx}"
        logger.warning(
            "Queue segment %d/%d %s attempt %d doorway centering assist %d/%d starts: %s",
            idx, total, tag_label, attempt, assist_count,
            self.queue_doorway_centering_max_attempts, reason)

        try:
            self.navigator.cancelTask()
            cancel_deadline = time.time() + 2.0
            while not self.navigator.isTaskComplete() and time.time() < cancel_deadline:
                time.sleep(0.05)
        except Exception as e:
            logger.warning(
                "Queue segment %d/%d doorway centering cancel warning: %s",
                idx, total, e)

        try:
            start_x, start_y, _ = self.navigator.getCurrentPose()
        except Exception:
            start_x, start_y = target_x, target_y

        deadline = time.time() + self.queue_doorway_centering_duration
        published = 0
        while time.time() < deadline:
            if self._get_state() == RobotState.CANCELLING:
                self._stop_direct_cmd()
                return False

            snapshot = self._queue_clearance_snapshot()
            open_enough, reason = self._queue_snapshot_is_doorway_open(snapshot)
            if not open_enough:
                logger.info(
                    "Queue segment %d/%d doorway centering stops early: %s",
                    idx, total, reason)
                break

            left = float(snapshot['left'])
            right = float(snapshot['right'])
            try:
                cx, cy, ctheta = self.navigator.getCurrentPose()
            except Exception:
                cx, cy, ctheta = start_x, start_y, target_theta

            approach_yaw = self._approach_bearing(
                float(cx), float(cy), float(target_x), float(target_y), float(target_theta))
            yaw_error = self._normalize_angle(approach_yaw - float(ctheta))
            side_error = left - right
            angular = (
                self.queue_doorway_centering_side_gain * side_error +
                self.queue_doorway_centering_yaw_gain * yaw_error
            )
            angular = max(
                -self.queue_doorway_centering_max_wz,
                min(self.queue_doorway_centering_max_wz, angular))

            self._publish_direct_cmd(
                self.queue_doorway_centering_speed,
                angular)
            published += 1
            time.sleep(0.10)

        self._stop_direct_cmd()
        try:
            end_x, end_y, _ = self.navigator.getCurrentPose()
            moved = self._distance_xy(float(start_x), float(start_y), float(end_x), float(end_y))
        except Exception:
            moved = 0.0

        ok = moved >= self.queue_doorway_centering_min_move or published >= 5
        logger.warning(
            "Queue segment %d/%d %s doorway centering assist finished: ok=%s moved=%.3fm "
            "duration=%.1fs published=%d",
            idx, total, tag_label, ok, moved,
            self.queue_doorway_centering_duration, published)
        return ok

    def _queue_waypoint_label(self, idx, waypoint):
        return waypoint.get('tag') or f"waypoint_{idx}"

    def _is_queue_critical_waypoint(self, idx, total, waypoint):
        tag = str(waypoint.get('tag') or '').lower()
        return tag in {'tag0', 'tag_0', 'home', 'charge', 'charging_station'}

    def _set_last_queue_summary(self, summary):
        with self._last_queue_summary_lock:
            self._last_queue_summary = dict(summary) if summary else None

    def _get_last_queue_summary(self):
        with self._last_queue_summary_lock:
            return dict(self._last_queue_summary) if self._last_queue_summary else None

    def _queue_skip_or_fail_segment(
            self, idx, total, waypoint, result, summary, consecutive_failures, reason):
        label = self._queue_waypoint_label(idx, waypoint)
        failure = {
            'index': idx,
            'total': total,
            'tag': waypoint.get('tag'),
            'label': label,
            'result': str(result),
            'reason': reason,
        }
        summary['failed'].append(failure)

        if not self.queue_continue_on_segment_failure:
            logger.error(
                "Queue segment %d/%d %s failed and continue-on-failure is disabled: %s",
                idx, total, label, result)
            return False

        if self._is_queue_critical_waypoint(idx, total, waypoint):
            logger.error(
                "Queue segment %d/%d %s failed and is critical; stopping queue: %s",
                idx, total, label, result)
            return False

        if consecutive_failures > self.queue_max_consecutive_failures:
            logger.error(
                "Queue segment %d/%d %s failed; consecutive failure limit reached (%d/%d).",
                idx, total, label, consecutive_failures, self.queue_max_consecutive_failures)
            return False

        summary['skipped'].append(failure)
        logger.error(
            "Queue segment %d/%d %s failed with %s; skipping this patrol waypoint and continuing.",
            idx, total, label, result)
        return True

    def _run_queue_stuck_recovery(self, idx, total, attempt, recovery_count):
        logger.warning(
            "Queue segment %d/%d attempt %d stuck for %.1fs; running recovery %d/%d.",
            idx,
            total,
            attempt,
            self.queue_stuck_timeout,
            recovery_count,
            self.queue_stuck_max_recoveries)
        try:
            self.navigator.cancelTask()
            cancel_deadline = time.time() + 3.0
            while not self.navigator.isTaskComplete() and time.time() < cancel_deadline:
                time.sleep(0.1)

            self.navigator.clearAllCostmaps()
            time.sleep(0.2)

            backup_ok = False
            backup_timeout = self.queue_stuck_backup_timeout
            if self.queue_stuck_backup_dist > 0.0 and self.queue_stuck_backup_speed > 0.0:
                expected_backup_time = self.queue_stuck_backup_dist / self.queue_stuck_backup_speed
                backup_timeout = min(self.queue_stuck_backup_timeout, expected_backup_time + 2.0)
            if self.queue_stuck_backup_dist > 0.0 and self.navigator.backup(
                backup_dist=self.queue_stuck_backup_dist,
                backup_speed=self.queue_stuck_backup_speed,
                time_allowance=int(math.ceil(backup_timeout))
            ):
                backup_result = self._wait_current_task_result(
                    f"queue_segment_{idx}_stuck_backup",
                    timeout_sec=backup_timeout,
                    drift_recovery=False)
                backup_ok = backup_result == TaskResult.SUCCEEDED
                logger.info(
                    "Queue segment %d/%d stuck backup result: %s (timeout=%.1fs)",
                    idx, total, backup_result, backup_timeout)
            else:
                logger.warning("Queue segment %d/%d stuck backup was rejected", idx, total)

            if backup_ok:
                scan_ready = self._wait_for_queue_recovery_scan(after_time=time.time(), timeout=0.8)
                if not scan_ready:
                    logger.warning(
                        "Queue segment %d/%d did not receive a fresh scan after backup; recovery spin may alternate.",
                        idx, total)

            spin_ok = False
            spin_delta, spin_reason = self._queue_recovery_spin_delta(recovery_count)
            should_spin = (
                abs(spin_delta) > 0.0 and
                (backup_ok or self.queue_stuck_spin_dist > 0.0)
            )
            if should_spin:
                logger.info(
                    "Queue segment %d/%d recovery spin %.2f rad after backup=%s: %s",
                    idx, total, spin_delta, backup_ok, spin_reason)
                if self.navigator.spin(
                    spin_dist=float(spin_delta),
                    time_allowance=int(math.ceil(self.queue_stuck_spin_timeout))
                ):
                    spin_result = self._wait_current_task_result(
                        f"queue_segment_{idx}_stuck_spin",
                        timeout_sec=self.queue_stuck_spin_timeout,
                        drift_recovery=False)
                    spin_ok = spin_result == TaskResult.SUCCEEDED
                    logger.info(
                        "Queue segment %d/%d stuck spin result: %s",
                        idx, total, spin_result)
                else:
                    logger.warning("Queue segment %d/%d stuck spin was rejected", idx, total)

            self.navigator.clearAllCostmaps()
            time.sleep(max(0.0, self.queue_segment_retry_delay))
            return backup_ok or spin_ok
        except Exception as e:
            logger.error("Queue segment %d/%d stuck recovery exception: %s", idx, total, e)
            try:
                self.navigator.cancelTask()
            except Exception:
                pass
            return False

    def _run_queue_waypoints_sequentially(self, waypoints, allow_structured=True):
        """Run queue goals one-by-one to avoid closed-loop paths confusing local control."""
        total = len(waypoints)
        summary = {
            'total': total,
            'completed': [],
            'failed': [],
            'skipped': [],
            'status': 'running',
        }
        self._set_last_queue_summary(summary)
        consecutive_failures = 0
        for idx, waypoint in enumerate(waypoints, start=1):
            x = float(waypoint['x'])
            y = float(waypoint['y'])
            theta = float(waypoint['theta'])
            tag = waypoint.get('tag')
            if idx == 1:
                cx, cy, _ = self.navigator.getCurrentPose()
                start_dist = self._distance_xy(cx, cy, x, y)
                if start_dist > self.queue_start_max_goal_distance:
                    msg = (
                        f"Queue segment 1/{total} start pose is {start_dist:.2f}m from "
                        f"first goal {tag or 'waypoint_1'} ({x:.2f}, {y:.2f}); "
                        f"current=({cx:.2f}, {cy:.2f})"
                    )
                    if self.queue_start_goal_distance_warn_only:
                        logger.warning(
                            "%s. Continuing because start-distance check is warn-only; "
                            "set initial pose for better accuracy.",
                            msg)
                    else:
                        logger.error(
                            "%s. Set initial pose before queue navigation.", msg)
                        self._mark_pose_untrusted(
                            f"queue_start_far_from_goal: {start_dist:.2f}m to {tag or 'waypoint_1'}")
                        return TaskResult.FAILED
            if self._get_state() == RobotState.CANCELLING:
                self.navigator.cancelTask()
                return TaskResult.CANCELED

            segment_result = TaskResult.FAILED
            stuck_recoveries_used = 0
            nav2_failure_recoveries_used = 0
            doorway_centering_used = 0
            recovery_retry_budget = 0
            attempt = 1
            while attempt <= self.queue_segment_max_attempts + recovery_retry_budget:
                if not self._wait_queue_segment_idle(idx, total):
                    return TaskResult.CANCELED

                max_attempts_for_log = self.queue_segment_max_attempts + recovery_retry_budget
                logger.info(
                    "Queue segment %d/%d attempt %d/%d: navigating directly to (%.2f, %.2f, %.2f)",
                    idx, total, attempt, max_attempts_for_log, x, y, theta
                )
                segment_started_at = time.time()
                segment_odom_baseline = self._snapshot_odom_map_baseline()
                accepted = self.navigator.goToPoseByPoint(x, y, theta)
                stuck_recovery_ran = False
                task_failed_by_stuck = False

                if not accepted:
                    logger.warning("Queue segment %d/%d was rejected by Nav2", idx, total)
                    segment_result = TaskResult.FAILED
                else:
                    bx, by, btheta = self.navigator.getCurrentPose()
                    stuck_baseline_pose = (float(bx), float(by), float(btheta))
                    stuck_baseline_time = time.time()
                    while not self.navigator.isTaskComplete():
                        if self._get_state() == RobotState.CANCELLING:
                            self.navigator.cancelTask()
                            return TaskResult.CANCELED
                        if not self._recover_from_pose_drift(f"queue_segment_{idx}_runtime"):
                            return TaskResult.FAILED
                        if not self._maybe_correct_map_pose_from_wheel_odom(
                                f"queue_segment_{idx}_odom_fusion", segment_odom_baseline):
                            return TaskResult.FAILED
                        if self._get_state() == RobotState.CANCELLING:
                            self.navigator.cancelTask()
                            return TaskResult.CANCELED
                        cx, cy, ctheta = self.navigator.getCurrentPose()
                        moved = self._distance_xy(cx, cy, stuck_baseline_pose[0], stuck_baseline_pose[1])
                        yaw_moved = abs(self._normalize_angle(ctheta - stuck_baseline_pose[2]))
                        if moved >= self.queue_stuck_min_move or yaw_moved >= self.queue_stuck_min_yaw:
                            stuck_baseline_pose = (float(cx), float(cy), float(ctheta))
                            stuck_baseline_time = time.time()
                        elif self._is_queue_segment_stuck(
                            stuck_baseline_pose, stuck_baseline_time, cx, cy, ctheta, x, y
                        ):
                            self._log_queue_doorway_diagnostic(
                                idx, total, attempt, stuck_recoveries_used + 1,
                                cx, cy, ctheta, x, y, theta,
                                moved, yaw_moved, time.time() - stuck_baseline_time,
                                tag=tag)
                            if stuck_recoveries_used >= self.queue_stuck_max_recoveries:
                                logger.error(
                                    "Queue segment %d/%d remains stuck and recovery budget is exhausted.",
                                    idx, total)
                                self.navigator.cancelTask()
                                segment_result = TaskResult.FAILED
                                task_failed_by_stuck = True
                                break
                            if doorway_centering_used < self.queue_doorway_centering_max_attempts:
                                centering_ok = self._run_queue_doorway_centering_assist(
                                    idx, total, attempt, doorway_centering_used + 1,
                                    x, y, theta, tag=tag)
                                if centering_ok:
                                    doorway_centering_used += 1
                                    recovery_retry_budget += 1
                                    segment_result = TaskResult.FAILED
                                    stuck_recovery_ran = True
                                    break
                            stuck_recoveries_used += 1
                            recovery_ok = self._run_queue_stuck_recovery(
                                idx, total, attempt, stuck_recoveries_used)
                            if not recovery_ok:
                                logger.error(
                                    "Queue segment %d/%d stuck recovery did not succeed.",
                                    idx, total)
                                segment_result = TaskResult.FAILED
                                task_failed_by_stuck = True
                                break
                            recovery_retry_budget += 1
                            segment_result = TaskResult.FAILED
                            stuck_recovery_ran = True
                            break
                        time.sleep(0.5)

                    if not stuck_recovery_ran and not task_failed_by_stuck:
                        segment_result = self.navigator.getResult()
                        logger.info(
                            "Queue segment %d/%d attempt %d/%d finished: %s",
                            idx, total, attempt, max_attempts_for_log, segment_result)

                if stuck_recovery_ran:
                    attempt += 1
                    continue

                if segment_result == TaskResult.SUCCEEDED:
                    break
                if segment_result == TaskResult.CANCELED:
                    return TaskResult.CANCELED

                elapsed = time.time() - segment_started_at
                path_available = self._queue_target_has_path(x, y, theta)
                can_recover_nav2_failure = (
                    self.queue_nav2_failure_recovery_enabled and
                    nav2_failure_recoveries_used < self.queue_nav2_failure_max_recoveries and
                    elapsed >= self.queue_nav2_failure_min_elapsed and
                    path_available
                )
                if can_recover_nav2_failure:
                    nav2_failure_recoveries_used += 1
                    try:
                        cx, cy, ctheta = self.navigator.getCurrentPose()
                    except Exception:
                        cx, cy, ctheta = x, y, theta
                    self._log_queue_nav2_failure_diagnostic(
                        idx, total, attempt, nav2_failure_recoveries_used,
                        cx, cy, ctheta, x, y, theta, elapsed, segment_result, tag=tag)
                    if doorway_centering_used < self.queue_doorway_centering_max_attempts:
                        centering_ok = self._run_queue_doorway_centering_assist(
                            idx, total, attempt, doorway_centering_used + 1,
                            x, y, theta, tag=tag)
                        if centering_ok:
                            doorway_centering_used += 1
                            recovery_retry_budget += 1
                            attempt += 1
                            continue
                    recovery_ok = self._run_queue_stuck_recovery(
                        idx, total, attempt, nav2_failure_recoveries_used)
                    if recovery_ok:
                        recovery_retry_budget += 1
                        attempt += 1
                        continue
                    logger.warning(
                        "Queue segment %d/%d Nav2-failure recovery did not complete; "
                        "falling back to normal segment failure handling.",
                        idx, total)

                can_retry = (
                    attempt < self.queue_segment_max_attempts and
                    elapsed <= self.queue_segment_early_failure_retry_window and
                    path_available
                )
                if not can_retry:
                    break

                logger.warning(
                    "Queue segment %d/%d failed %.2fs after dispatch but path is available; "
                    "waiting %.1fs and retrying current segment.",
                    idx, total, elapsed, self.queue_segment_retry_delay)
                time.sleep(max(0.0, self.queue_segment_retry_delay))
                attempt += 1

            if segment_result != TaskResult.SUCCEEDED:
                consecutive_failures += 1
                if self._queue_skip_or_fail_segment(
                        idx, total, waypoint, segment_result, summary,
                        consecutive_failures, "segment navigation failed"):
                    self._set_last_queue_summary(summary)
                    continue
                summary['status'] = 'failed'
                self._set_last_queue_summary(summary)
                return segment_result

            finalize_result = self._finalize_queue_segment_pose(
                idx, total, x, y, theta, tag=tag)
            if finalize_result != TaskResult.SUCCEEDED:
                consecutive_failures += 1
                if self._queue_skip_or_fail_segment(
                        idx, total, waypoint, finalize_result, summary,
                        consecutive_failures, "segment finalization failed"):
                    self._set_last_queue_summary(summary)
                    continue
                summary['status'] = 'failed'
                self._set_last_queue_summary(summary)
                return finalize_result

            if self.queue_segment_refine_enabled and not self.queue_segment_finalize_enabled:
                refine_result = self._maybe_refine_queue_segment_pose(
                    idx, total, (x, y, theta))
                if refine_result != TaskResult.SUCCEEDED:
                    consecutive_failures += 1
                    if self._queue_skip_or_fail_segment(
                            idx, total, waypoint, refine_result, summary,
                            consecutive_failures, "segment heading refinement failed"):
                        self._set_last_queue_summary(summary)
                        continue
                    summary['status'] = 'failed'
                    self._set_last_queue_summary(summary)
                    return refine_result

            consecutive_failures = 0
            summary['completed'].append({
                'index': idx,
                'total': total,
                'tag': tag,
                'label': self._queue_waypoint_label(idx, waypoint),
            })
            self._set_last_queue_summary(summary)

        summary['status'] = 'partial_succeeded' if summary['skipped'] else 'succeeded'
        self._set_last_queue_summary(summary)
        if summary['skipped']:
            skipped_labels = ", ".join(item['label'] for item in summary['skipped'])
            logger.warning(
                "Queue navigation completed with skipped patrol waypoint(s): %s",
                skipped_labels)
        return TaskResult.SUCCEEDED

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
        self.app.add_url_rule('/current_pose', view_func=self._handle_get_current_pose, methods=['GET'])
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

    def _handle_set_initial_pose(self):
        data = request.get_json() or {}
        pose = data.get('pose')
        if not pose: return jsonify({'error': 'No pose'}), 400
        try:
            x = float(pose['x'])
            y = float(pose['y'])
            theta = self._normalize_angle(float(pose['theta']))
            self._save_pose_to_file(x, y, theta, source="manual_initial_pose")
            generation = self._bump_localization_generation()
            threading.Thread(
                target=self._apply_manual_initial_pose,
                args=(x, y, theta, generation),
                name="ManualRelocalization",
                daemon=True).start()
            if self._get_state() == RobotState.ERROR:
                self._set_state(RobotState.IDLE)
            logger.info(
                "Manual initial pose accepted: x=%.3f, y=%.3f, theta=%.3f",
                x, y, theta)
            return jsonify({'status': 'success', 'switch_pending': True}), 200
        except Exception as e:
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
                'nav2_active': motion['nav_action_active'],
                'cmd_vel_active': motion['cmd_vel_active'],
                'authoritative': True,
            },
            'docking_status': docking_status,
            'charge_signal_active': self._is_charge_signal_active(),
            'motion': motion,
            'localization': self._get_localization_status(),
            'last_queue_summary': self._get_last_queue_summary(),
        }), 200

    def _handle_get_current_pose(self):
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
                       'pose': cached_pose
                   }), 200
               return jsonify({
                   'status': 'unlocalized',
                   'localized': False,
                   'stale': False,
                   'reason': 'TF map->base_link unavailable',
                   'pose': None
               }), 200
           x, y, yaw = self.navigator.getCurrentPose()
           localized = all(math.isfinite(v) for v in (x, y, yaw))
           status = 'success' if localized else 'unlocalized'
           if localized:
               self._cache_reported_pose(x, y, yaw)
           return jsonify({
               'status': status,
               'localized': localized,
               'stale': False,
               'reason': '' if localized else 'pose has non-finite coordinates',
               'pose': {'x': x, 'y': y, 'theta': yaw}
           }), 200
        except Exception as e:
            return jsonify({'error': str(e)}), 500

    def _navigation_request_allowed(self):
        """Allow new nav after ERROR once the previous nav thread has finished."""
        state = self._get_state()
        if state in (
            RobotState.NAVIGATING,
            RobotState.CANCELLING,
            RobotState.DOCKING,
            RobotState.LEAVING_CHARGER,
        ):
            return False
        return state in (RobotState.IDLE, RobotState.CHARGING)

    def _handle_navigate_to_pose(self):
        if not self._navigation_request_allowed():
            return jsonify({'error': 'Robot is busy'}), 409
        if not self._enforce_pose_health_or_lock("navigate_to_pose precheck"):
            return jsonify({'error': 'Robot localization is not ready'}), 409
        data = request.get_json() or {}
        pose = data.get('pose')
        if not pose: return jsonify({'error': 'No pose'}), 400
        
        self._set_state(RobotState.NAVIGATING)
        self.nav_thread = threading.Thread(target=self.run_navigation_task, args=('SINGLE', pose))
        self.nav_thread.start()
        return jsonify({'status': 'success'})
    
    def _handle_follow_waypoints(self):
        if not self._navigation_request_allowed():
            return jsonify({'error': 'Robot is busy'}), 409
        if not self._enforce_pose_health_or_lock("follow_waypoints precheck"):
            return jsonify({'error': 'Robot localization is not ready'}), 409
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
        self._set_state(RobotState.NAVIGATING)
        self.nav_thread = threading.Thread(target=self.run_navigation_task, args=('WAYPOINTS', queue_request))
        self.nav_thread.start()
        return jsonify({'status': 'success'})

    def _handle_go_home(self):
        if not self._navigation_request_allowed():
            return jsonify({'error': 'Robot is busy'}), 409
        if not self._enforce_pose_health_or_lock("go_home precheck"):
            return jsonify({'error': 'Robot localization is not ready'}), 409
        data = request.get_json() or {}
        pose = data.get('pose')
        if not pose: return jsonify({'error': 'No pose'}), 400

        self._set_state(RobotState.NAVIGATING)
        self.nav_thread = threading.Thread(target=self.run_go_home_task, args=(pose,))
        self.nav_thread.start()
        return jsonify({'status': 'success'})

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
        self._set_state(RobotState.CANCELLING)
        self.navigator.cancelTask()
        self._stop_bag_record()
        time.sleep(1.0) 
        self._set_state(RobotState.IDLE)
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
        self._nav_task_active.set()
        self._set_navigation_phase("nav2")
        nav_result = TaskResult.FAILED
        try:
            self._start_bag_record(task_label=f"nav_{mode.lower()}")
            was_charging = (self._get_state() == RobotState.CHARGING)
            final_queue_goal = None
            if not self._ensure_undocked():
                self._set_state(RobotState.IDLE)
                nav_result = TaskResult.FAILED
                return

            if was_charging:
                self._move_clear_of_dock()

            if self._get_internal_state_value() == RobotState.LEAVING_CHARGER.value:
                self._set_state(RobotState.NAVIGATING)

            if mode == 'SINGLE':
                def _wait_nav_result():
                    while not self.navigator.isTaskComplete():
                        if self._get_state() == RobotState.CANCELLING:
                            return None
                        if not self._recover_from_pose_drift("single_navigation_runtime"):
                            return TaskResult.FAILED
                        if self._get_state() == RobotState.CANCELLING:
                            return None
                        time.sleep(0.5)
                    return self.navigator.getResult()

                nav_result = TaskResult.FAILED
                max_attempts = 2
                goal_theta_nav = self._normalize_angle(float(data.get('theta', 0.0)))
                for attempt in range(1, max_attempts + 1):
                    cx, cy, _ = self.navigator.getCurrentPose()
                    if self.single_approach_bearing_enabled and attempt == 1:
                        nav_yaw = self._approach_bearing(
                            cx, cy, float(data['x']), float(data['y']), goal_theta_nav)
                        logger.info(
                            "Single navigation phase-1 to XY: (%.2f, %.2f) nav_yaw=%.3f (target_theta=%.3f)",
                            float(data['x']), float(data['y']), nav_yaw, goal_theta_nav)
                    else:
                        nav_yaw = goal_theta_nav
                    if not self.navigator.goToPoseByPoint(
                            float(data['x']), float(data['y']), nav_yaw):
                        logger.warning(
                            "Single navigation goal was rejected by Nav2 (attempt %d/%d)",
                            attempt, max_attempts)
                        continue
                    ret = _wait_nav_result()
                    if ret is None:
                        nav_result = TaskResult.CANCELED
                        return
                    nav_result = ret
                    if nav_result == TaskResult.SUCCEEDED:
                        break
                    if nav_result == TaskResult.FAILED and attempt < max_attempts:
                        logger.warning(
                            "Single navigation failed after drift recovery (attempt %d/%d), retrying current goal.",
                            attempt, max_attempts)
            else:
                prepared_waypoints = self._prepare_queue_waypoints(data)
                if not prepared_waypoints:
                    logger.info("Queue navigation skipped because all waypoints are already within %.2f m of the current pose.",
                                self.queue_start_skip_distance)
                    nav_result = TaskResult.SUCCEEDED
                    return
                final_queue_goal = (
                    prepared_waypoints[-1]['x'],
                    prepared_waypoints[-1]['y'],
                    prepared_waypoints[-1]['theta'],
                )
                nav_result = self._run_queue_waypoints_sequentially(prepared_waypoints)

            if (
                mode == 'SINGLE' and
                nav_result == TaskResult.SUCCEEDED and
                self.post_goal_refine_enabled and
                self._get_state() != RobotState.CANCELLING
            ):
                self._set_navigation_phase("finalize")
                try:
                    x_now, y_now, theta_now = self.navigator.getCurrentPose()
                    goal_dist = self._distance_xy(
                        x_now, y_now, float(data['x']), float(data['y']))
                    if goal_dist > 0.80:
                        logger.error(
                            "Single navigation reported success but robot is %.2f m from goal; treating as failure.",
                            goal_dist)
                        nav_result = TaskResult.FAILED
                    else:
                        goal_theta = self._normalize_angle(float(data.get('theta', 0.0)))
                        finalize_result = self._finalize_single_goal_pose(
                            float(data['x']),
                            float(data['y']),
                            goal_theta)
                        if finalize_result != TaskResult.SUCCEEDED:
                            x_now, y_now, theta_now = self.navigator.getCurrentPose()
                            goal_dist = self._distance_xy(
                                x_now, y_now, float(data['x']), float(data['y']))
                            yaw_error = abs(self._normalize_angle(goal_theta - float(theta_now)))
                            logger.error(
                                "Single goal finalize failed (%s): dist=%.3f m yaw=%.3f rad "
                                "(tol %.3f m / %.3f rad)",
                                finalize_result,
                                goal_dist,
                                yaw_error,
                                self.single_final_refine_distance,
                                self.single_final_yaw_tolerance)
                            nav_result = TaskResult.FAILED
                except Exception as e:
                    logger.warning("Post-success distance validation failed: %s", e)

            if self._get_state() == RobotState.CANCELLING:
                nav_result = TaskResult.CANCELED

            if (
                mode != 'SINGLE' and
                nav_result == TaskResult.SUCCEEDED and
                final_queue_goal is not None and
                self.post_goal_refine_enabled and
                self._get_state() != RobotState.CANCELLING
            ):
                self._set_navigation_phase("finalize")
                self._maybe_refine_queue_final_pose(final_queue_goal)

            if nav_result == TaskResult.FAILED and self._get_state() != RobotState.CANCELLING:
                self._set_manual_relocalization_required(
                    False,
                    "navigation failed; keep auto-localization mode"
                )
                logger.error("Navigation failed; returning to IDLE because robot is stopped.")
                self._set_state(RobotState.IDLE)
                return
        except Exception as e:
            logger.exception(f"Nav task error: {e}")
            nav_result = TaskResult.FAILED
            self._set_state(RobotState.IDLE)
        finally:
            self._record_navigation_finished(nav_result, mode=mode)
            self._nav_task_active.clear()
            self._stop_bag_record()
            self._sync_idle_or_charging_state()

    def run_go_home_task(self, pose: dict):
        self._nav_task_active.set()
        try:
            self._start_bag_record(task_label="go_home")
            if not self._ensure_undocked():
                self._set_state(RobotState.IDLE)
                return

            nav_result = self._prepare_home_docking_pose(pose)
            if nav_result == TaskResult.CANCELED:
                return

            if nav_result == TaskResult.SUCCEEDED and not self.docking_client:
                logger.error("Docking client is unavailable after go-home navigation.")
                self._set_state(RobotState.IDLE)
                return

            if nav_result == TaskResult.SUCCEEDED and self.docking_client:
                self._set_state(RobotState.DOCKING)
                if not self._ensure_home_docking_pose(pose):
                    logger.error("Go-home pose changed before docking; refusing to reverse.")
                    self._set_state(RobotState.IDLE)
                    return
                if not self.docking_client.start_docking():
                    logger.error("Failed to call /start_docking service.")
                    self._set_state(RobotState.IDLE)
                    return
                t0 = time.time()
                while time.time() - t0 < 60.0:
                    ds = self.docking_client.get_status()
                    if ds == "CHARGING":
                        self._set_state(RobotState.CHARGING)
                        return
                    elif ds == "FAILED":
                        logger.error("Docking failed after go-home pose alignment.")
                        self._set_state(RobotState.IDLE)
                        return
                    time.sleep(1.0)
                logger.error("Docking did not reach CHARGING within timeout.")
                self._set_state(RobotState.IDLE)
            elif nav_result != TaskResult.SUCCEEDED:
                logger.error("Go-home navigation failed: %s", nav_result)
                self._set_state(RobotState.IDLE)
        except Exception as e:
            logger.exception(f"GoHome task error: {e}")
            self._set_state(RobotState.IDLE)
        finally:
            self._nav_task_active.clear()
            self._stop_bag_record()
            if self._get_internal_state_value() != RobotState.CHARGING.value:
                self._sync_idle_or_charging_state()

    def _handle_start_mapping(self):
        if not self.navigation_manager: return jsonify({'error': 'No manager'}), 500
        
        # 建图模式记录的数据话题为 /scan 
        self._mark_pose_untrusted("mapping mode started")
        self._start_bag_record(task_label="mapping", topics=["/scan", "/tf_static", "/imu/data_raw"])
        self.navigation_manager.start_mapping_launch()
        return jsonify({'status': 'success'})
    
    def _handle_update_mapping(self):
        if not self.navigation_manager: return jsonify({'error': 'No manager'}), 500
        
        # 局部地图更新模式记录的数据话题为 /scan
        data = request.get_json() or {}
        name = data.get('map_name', 'map')
        self._mark_pose_untrusted("update mapping mode started")
        self._start_bag_record(task_label="update_mapping", topics=["/scan", "/tf_static", "/imu/data_raw"])
        self.navigation_manager.start_update_mapping_launch(os.path.join(MAP_BASE_DIR, name))
        return jsonify({'status': 'success'})

    def _handle_save_map(self):
        self._stop_bag_record()
        
        data = request.get_json() or {}
        name = data.get('map_name', 'map')
        res = self.navigation_manager.save_pbstream_and_pgm(os.path.join(MAP_BASE_DIR, name))
        return jsonify({'status': 'success' if res == 0 else 'error'})

    def _handle_change_map(self):
        data = request.get_json() or {}
        name = data.get('map_name')
        generation = self._bump_localization_generation()
        self._mark_pose_untrusted(f"map changed to {name}")
        self._navigation_localization_ready.clear()
        startup_mode = (
            "navigation_local_initializing"
            if STARTUP_LOCALIZATION_CONFIG == NAVIGATION_LOCALIZATION_CONFIG
            else "startup_global"
        )
        self._set_localization_mode(startup_mode, STARTUP_LOCALIZATION_CONFIG)
        if self.navigation_manager.change_map(os.path.join(MAP_BASE_DIR, name)):
            threading.Thread(
                target=self._restore_initial_pose_when_ready,
                args=(generation,),
                name="PoseRestorer",
                daemon=True).start()
            return jsonify({'status': 'success'})
        return jsonify({'error': 'fail'}), 410

    def set_nav_handle(self, navigation_manager: SlamProcessManager):
        self.navigation_manager = navigation_manager
        self._start_pose_persistence()

    def start(self, use_thread=False):
        if use_thread:
            t = threading.Thread(target=self.app.run, kwargs={'host':self.host, 'port':self.port, 'debug':self.debug, 'use_reloader':False}, daemon=True)
            t.start()
        else:
            self.app.run(host=self.host, port=self.port, debug=self.debug)

if __name__ == '__main__':
    server = NavigationServer(debug=False)
    server.start()
