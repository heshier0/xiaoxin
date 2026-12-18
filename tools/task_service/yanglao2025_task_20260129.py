#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# ===================== 必须在 import pygame 之前设置 =====================
# 关键：禁用 X11 显示，避免 headless 环境下 xcb_connection_has_error()
import os
os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "alsa")

from flask import Flask, request, jsonify
import requests
import json
import time

import uuid
import sqlite3
from contextlib import contextmanager
import threading
import signal
import sys
from pathlib import Path
from PIL import Image
import logging
from flask import send_from_directory
from werkzeug.utils import secure_filename
import subprocess

from std_msgs.msg import String
from geometry_msgs.msg import Vector3
from robot_control_node.msg import HeadState
import fcntl

import pygame  # <--- 用于播放音频（全局只 init 一次）
import tempfile

# 尝试添加 ROS2 的 Python 包路径，systemd 环境下可能需要
ros_python_path = "/opt/ros/humble/lib/python3.10/site-packages"
if ros_python_path not in sys.path:
    sys.path.insert(0, ros_python_path)

# ===================== 尝试导入 ROS2 相关模块 =====================
ROS2_AVAILABLE = False
try:
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import BatteryState, CompressedImage
    from std_srvs.srv import Empty

    ROS2_AVAILABLE = True
except ImportError:
    logging.warning("ROS2 未安装或不可用，电池监控和拍照功能将被禁用")

# ===================== 新增导入 =====================
import paho.mqtt.client as mqtt
import queue

# ===================== 初始化 =====================
app = Flask(__name__)

# ===================== 日志配置（按日期轮转） =====================
import os
from datetime import datetime, timedelta, time as dt_time
import re

class DailyFileHandler(logging.FileHandler):
    """自定义日志处理器：每次写日志时检查日期，跨天自动切换文件"""
    def __init__(self, log_dir):
        self.log_dir = log_dir
        os.makedirs(log_dir, exist_ok=True)
        super().__init__(self._get_today_file(), encoding='utf-8')

    def _get_today_file(self):
        date = datetime.now().strftime("%Y%m%d")
        return os.path.join(self.log_dir, f"tauri_ros_service_{date}.log")

    def emit(self, record):
        current_file = self._get_today_file()
        if current_file != self.baseFilename:
            self.baseFilename = current_file
            if self.stream:
                self.stream.close()
            self.stream = self._open()
        super().emit(record)

    def fsync(self):
        """把已写入的日志从页缓存刷到磁盘。失败时抛出，调用方不得继续发重启命令。"""
        self.acquire()
        try:
            stream = self.stream
            if stream is None or stream.closed:
                raise RuntimeError("任务日志没有打开，无法 fsync")
            stream.flush()
            os.fsync(stream.fileno())
        finally:
            self.release()

LOG_DIR = Path("/home/user/robot_log")
os.makedirs(LOG_DIR, exist_ok=True)

handler = DailyFileHandler(LOG_DIR)
handler.setFormatter(logging.Formatter('%(asctime)s - %(name)s - %(levelname)s - %(message)s'))

logging.basicConfig(
    level=logging.INFO,
    format='%(asctime)s - %(name)s - %(levelname)s - %(message)s',
    handlers=[handler]
)
logger = logging.getLogger("robot_pgm_service")


def durable_info(message, *args):
    """写日志并 fsync。日志模块会吞掉 emit 异常，所以这里直接写 handler。"""
    record = logger.makeRecord(
        logger.name, logging.INFO, "(task_service)", 0, message, args, None)
    handler.acquire()
    try:
        handler.emit(record)
        handler.fsync()
    finally:
        handler.release()

# ===================== 配置常量 =====================
UPGRADED_DIR = Path("/home/user/upgraded")
MAX_UPGRADE_FILE_SIZE = 64 * 1024 * 1024

ROBOT_NAV_URL = "http://localhost:2333/navigate_to_pose"
ROBOT_NAV_STATE_URL = "http://localhost:2333/nav_state"
ROBOT_CANCEL_NAV_URL = "http://localhost:2333/cancel_navigation"
ROBOT_DEPTH_STATUS_URL = "http://localhost:2333//depth_obstacle_status"
ROBOT_GO_HOME_URL = "http://localhost:2333/go_home"
ROBOT_ACK_TASK_RESULT_URL = "http://localhost:2333/ack_task_result"
PGM_TARGET_DIR = Path("/home/user/robot_xiaoxin_ws/maps")
SERVER_HOST = "0.0.0.0"
SERVER_PORT = 4333
NAV_STATE_QUERY_INTERVAL = 5
NAVIGATION_POINT_MAX_ATTEMPTS = 3
RETURN_HOME_MAX_ATTEMPTS = 3
RETURN_HOME_MAX_DURATION_SEC = 15 * 60
RETURN_HOME_CHANGE_CONFIRMATION = None
ROBOT_STAY_TIME = 20
UPLOAD_MAP_INFO_URL = "https://yanglao2025.woosiyuan.com/robot/uploadRobotMapInfo"
JAVA_TASK_URL = "https://yanglao2025.woosiyuan.com/robot/setClientTask"
JAVA_SEND_PHOTO_URL = "https://yanglao2025.woosiyuan.com/robot/getClientPhoto"

JAVA_INSPECTION_PHOTO_URL = "https://yanglao2025.woosiyuan.com/robot/inspectionPhoto"

ROBOT_JSON_PATH = Path("/home/user/robot.json")
DISPATCH_DB_PATH = ROBOT_JSON_PATH.with_name('navigation_dispatch.sqlite3')
TASK_REPORT_LOCK = threading.RLock()

UPDATE_TASK_STATE_URL = "https://yanglao2025.woosiyuan.com/system/updateTaskState"
# 云端导航执行状态；人工取消和急停按业务约定归入已删除。
TASK_STATUS_NOT_STARTED = 0
TASK_STATUS_RUNNING = 1
TASK_STATUS_COMPLETED = 2
TASK_STATUS_TIMED_OUT = 3
TASK_STATUS_INTERRUPTED = 4
TASK_STATUS_DELETED = 5
TASK_STATUS_NAMES = {0: '未执行', 1: '执行中', 2: '执行完毕',
                     3: '超时', 4: '中断', 5: '已删除'}
BED_WETTING_URL = "https://yanglao2025.woosiyuan.com/robot/clientBedWetInfo"

# ===================== 日志上传配置 =====================
LOG_UPLOAD_URL = "https://yanglao2025.woosiyuan.com/robot/uploadRobotLog"
ROBOT_SERVICE_HEARTBEAT_URL = "https://yanglao2025.woosiyuan.com/robot/robotServiceHeartbeat"
ROBOT_SERVICE_HEARTBEAT_INTERVAL = 60
LOG_DIR = Path("/home/user/robot_log")

current_task_event = threading.Event()
return_home_requested = threading.Event()

# ===================== MQTT 配置 =====================
MQTT_BROKER = '47.96.115.201'
MQTT_PORT = 1884
MQTT_USER = 'wsy'
MQTT_PASSWORD = 'wsy20!('
MQTT_CLIENT_ID = 'robot_client_' + str(int(time.time()))
MQTT_SUBSCRIBE_QOS = 2

# ===================== 头部运动配置常量 =====================
HEAD_MOVE_DELAY = 6
HEAD_POSITION_TOPIC = '/head_position'
HEAD_MOVE_RETRY_TIMES = 1
HEAD_MOVE_RETRY_INTERVAL = 0.5

TASK_DISPATCH_LOCK = threading.Lock()

# ===================== 音频播放配置 =====================
AUDIO_PLAY_TIMEOUT = 30  # 单次音频最大播放时长（秒），防止坏文件死循环

# ===================== 全局变量配置类 =====================
class GlobalConfig:
    v_total_travel = 0
    h_total_travel = 0
    LOW_BATTERY_COUNT = 0
    global_charge_state = -1
    last_return_home_timestamp = 0


# ===================== pygame.mixer 全局初始化/销毁 =====================
_mixer_initialized = False
_mixer_init_lock = threading.Lock()

mqtt_task_queue = queue.Queue()

# 音量百分比，按设备本地时间切换，不代表实际分贝。
DEFAULT_VOLUME = 85
NIGHT_VOLUME = 60
_volume_lock = threading.Lock()


def set_pcm_volume(volume: int) -> bool:
    """设置系统 PCM 音量，失败时记录原因。"""
    if type(volume) is not int or not 0 <= volume <= 100:
        logger.error("音量百分比必须为 0-100 的整数: %r", volume)
        return False
    try:
        result = subprocess.run(
            ["amixer", "set", "PCM", f"{volume}%"],
            capture_output=True, text=True, timeout=10)
        if result.returncode == 0:
            logger.info("系统音量已设置为 %s%%", volume)
            return True
        logger.error("设置 PCM 音量失败: %s", result.stderr)
    except (OSError, subprocess.TimeoutExpired) as error:
        logger.error("设置 PCM 音量异常: %s", error)
    return False


def get_current_volume() -> int:
    """读取所有 PCM 声道中的最大音量，失败返回 -1。"""
    try:
        result = subprocess.run(
            ["amixer", "get", "PCM"], capture_output=True, text=True, timeout=10)
        if result.returncode == 0:
            volumes = [int(value) for value in re.findall(r"\[(\d{1,3})%\]", result.stdout)]
            if volumes and all(0 <= value <= 100 for value in volumes):
                return max(volumes)
        logger.error("读取 PCM 音量失败: %s", result.stderr)
    except (OSError, subprocess.TimeoutExpired) as error:
        logger.error("读取 PCM 音量异常: %s", error)
    return -1


def should_use_night_volume() -> bool:
    current_time = datetime.now().time()
    return current_time >= dt_time(17, 0) or current_time < dt_time(8, 0)


def apply_volume_policy(force: bool = False):
    with _volume_lock:
        current_volume = get_current_volume()
        is_night = should_use_night_volume()
        target = NIGHT_VOLUME if is_night else DEFAULT_VOLUME
        if force or current_volume != target:
            set_pcm_volume(target)


def volume_policy_worker():
    """每个整点应用音量策略，异常后一分钟重试。"""
    while True:
        try:
            now = datetime.now()
            next_hour = now.replace(minute=0, second=0, microsecond=0) + timedelta(hours=1)
            time.sleep((next_hour - now).total_seconds())
            apply_volume_policy()
        except Exception as error:
            logger.error("音量监控异常: %s", error)
            time.sleep(60)


def start_volume_policy_monitor():
    apply_volume_policy(force=True)
    volume_thread = threading.Thread(target=volume_policy_worker, daemon=True)
    volume_thread.start()
    return volume_thread

def init_global_mixer():
    """
    全局只调用一次 pygame.mixer.init()
    在 __main__ 启动时调用，所有音频播放线程共享同一个 mixer
    """
    global _mixer_initialized
    with _mixer_init_lock:
        if _mixer_initialized:
            return True
        try:
            pygame.mixer.init(frequency=22050, size=-16, channels=2, buffer=4096)
            _mixer_initialized = True
            logger.info("✅ [Global] pygame.mixer 全局初始化成功")
            return True
        except Exception as e:
            logger.error(f"❌ [Global] pygame.mixer 初始化失败: {e}")
            return False


def quit_global_mixer():
    """
    全局只调用一次 pygame.mixer.quit()
    在程序退出时（signal_handler / finally）调用
    """
    global _mixer_initialized
    with _mixer_init_lock:
        if not _mixer_initialized:
            return
        try:
            # 先停掉正在播放的音乐
            try:
                pygame.mixer.music.stop()
            except:
                pass
            pygame.mixer.quit()
            _mixer_initialized = False
            logger.info("🛑 [Global] pygame.mixer 已全局销毁")
        except Exception as e:
            logger.error(f"❌ [Global] pygame.mixer 销毁异常: {e}")


# ===================== 音频播放锁（防止并发抢占 mixer） =====================
_audio_play_lock = threading.Lock()


# ============================================================

ros_python_path = "/opt/ros/humble/lib/python3.10/site-packages"
if ros_python_path not in sys.path:
    sys.path.insert(0, ros_python_path)


def safe_read_robot_json():
    if not ROBOT_JSON_PATH.exists():
        raise RuntimeError("robot.json does not exist")

    with open(ROBOT_JSON_PATH, "r", encoding="utf-8") as f:
        fcntl.flock(f, fcntl.LOCK_SH)
        return json.load(f)


def safe_update_robot_json(patch: dict):
    if not ROBOT_JSON_PATH.exists():
        raise RuntimeError("robot.json does not exist, abort update")

    with open(ROBOT_JSON_PATH, "r+", encoding="utf-8") as f:
        fcntl.flock(f, fcntl.LOCK_EX)

        try:
            data = json.load(f)
            if not isinstance(data, dict):
                raise ValueError("robot.json root must be dict")
        except (json.JSONDecodeError, ValueError) as e:
            raise RuntimeError(f"robot.json corrupted, abort update: {e}")

        data.update(patch)

        f.seek(0)
        f.truncate()
        json.dump(data, f, ensure_ascii=False, indent=4)


# ===================== Head State 消息结构 =====================
class HeadStateSubscriber:
    def __init__(self):
        self.data_received = False
        self.node = None
        self.subscription = None

    def subscribe_once(self):
        if not ROS2_AVAILABLE:
            return False
        try:
            self.node = rclpy.create_node('head_state_temp_reader')
            # 在 subscribe_once() 中
            self.subscription = self.node.create_subscription(
                HeadState,
                '/head_state',
                self._callback,
                1
            )
            self.data_received = False

            end_time = time.time() + 5.0
            while not self.data_received and time.time() < end_time:
                rclpy.spin_once(self.node, timeout_sec=0.1)
            return self.data_received
        except Exception as e:
            logger.error(f"❌ 读取 /head_state 失败: {e}")
            return False
        finally:
            self.cleanup()

    def _callback(self, msg):
        logger.info(msg)
        try:
            v_total = msg.v_total_travel
            h_total = msg.h_total_travel
            GlobalConfig.v_total_travel = v_total // 2
            GlobalConfig.h_total_travel = h_total // 2

            logger.info(
                f"✅ 成功读取 HeadState: "
                f"v_total_travel={v_total}, h_total_travel={h_total} "
                f"→ 缓存值: V={GlobalConfig.v_total_travel}, H={GlobalConfig.h_total_travel}"
            )
            self.data_received = True
        except Exception as e:
            logger.error(f"❌ 解析 HeadState 消息失败: {e}")
            self.data_received = False

    def cleanup(self):
        if self.subscription:
            self.node.destroy_subscription(self.subscription)
        if self.node:
            self.node.destroy_node()


# ===================== Alarm State 处理函数 =====================
def execute_eye_window_script():
    try:
        logger.info("🔴 检测到急停信号，开始执行Eye窗口调整脚本...")
        result = subprocess.run(
            ["bash", "-c", "sleep 3 && xrandr --output  HDMI-1 --mode 1280x800 --pos 0x0 --primary "
                           "&& DEV_ID=$(xinput list | grep 'TouchScreen' | head -2 | awk '{print $5}' | cut -d= -f2 | sed -n '2p') "
                           "&& xinput map-to-output $DEV_ID HDMI-1"
                           "&& xrandr --output HDMI-2 --mode 1024x600 --pos 1280x0 && wmctrl -r 'Eye' -e 0,1280,50,1024,600"],
            capture_output=True,
            text=True,
            timeout=10
        )
        if result.returncode == 0:
            logger.info("✅ Eye窗口调整脚本执行成功")
        else:
            logger.error(f"❌ Eye窗口调整脚本执行失败，错误输出：{result.stderr}")
    except subprocess.TimeoutExpired:
        logger.error("❌ Eye窗口调整脚本执行超时（10秒）")
    except Exception as e:
        logger.error(f"❌ 执行Eye窗口脚本时发生异常：{str(e)}")


def update_robot_json_charge_status(charge_value):
    try:
        logger.debug("写入充电状态：%s", charge_value)
        safe_update_robot_json({
            "charge_status": charge_value
        })
    except Exception as e:
        logger.error(f"❌ 更新robot.json充电状态失败：{str(e)}")


# ===================== Alarm State 订阅器 =====================
class AlarmStateSubscriber(Node):
    def __init__(self):
        super().__init__('alarm_state_subscriber')
        self.subscription = self.create_subscription(
            String,
            '/alarm_state',
            self.listener_callback,
            10
        )
        logger.info("🚨 已订阅 /alarm_state 话题")

    def listener_callback(self, msg):
        try:
            payload = msg.data.strip()
            if not payload:
                logger.warning("⚠️ 收到空的 alarm_state 消息")
                return

            alarm_data = json.loads(payload)
            previous_alarm = getattr(self, '_last_logged_alarm', {})
            for key, label, active, normal in (
                ("charge_state", "充电信号", "已接通，正在充电", "已断开，未充电"),
                ("urgent_stop", "急停", "已按下", "已解除"),
                ("front_collision", "前碰撞条", "已触发", "正常，未触发"),
                ("back_collision", "后碰撞条", "已触发", "正常，未触发"),
            ):
                if key not in alarm_data:
                    continue
                value = alarm_data[key].get("value")
                if key not in previous_alarm or value != previous_alarm[key].get("value"):
                    state = {0: active, 1: normal}.get(value, "未知")
                    log = logger.warning if key != "charge_state" and value == 0 else logger.info
                    log("%s状态：%s（value=%s）", label, state, value)
            self._last_logged_alarm = alarm_data

            urgent_stop = alarm_data.get("urgent_stop", {})
            if urgent_stop.get("value") == 1:
                threading.Thread(target=execute_eye_window_script, daemon=True).start()

            charge_state = alarm_data.get("charge_state", {})
            charge_value = charge_state.get("value")

            GlobalConfig.global_charge_state = charge_value

            if charge_value == 0 or charge_value == 1 or charge_value == -1:
                threading.Thread(target=update_robot_json_charge_status, args=(charge_value,), daemon=True).start()

        except json.JSONDecodeError as e:
            logger.error(f"❌ 接收到的 alarm_state 不是合法JSON: {payload}, 错误: {e}")
        except Exception as e:
            logger.error(f"❌ 处理 alarm_state 消息异常: {e}")


# ===================== 头部运动控制函数 =====================
def publish_head_position(x: int, y: int, z: float = 0.0) -> bool:
    if not ROS2_AVAILABLE:
        logger.warning("⚠️ ROS2 不可用，无法发布头部位置指令")
        return False

    if not isinstance(x, int) or not isinstance(y, int):
        logger.error(f"❌ 头部位置参数类型错误 - x:{type(x)}, y:{type(y)}，必须为整数")
        return False

    for retry in range(HEAD_MOVE_RETRY_TIMES):
        try:
            node = rclpy.create_node(f'head_position_publisher_temp_{int(time.time())}')
            publisher = node.create_publisher(Vector3, HEAD_POSITION_TOPIC, 10)
            time.sleep(2)

            msg = Vector3()
            msg.x = round(float(x), 1)
            msg.y = round(float(y), 1)
            msg.z = 0.0

            publisher.publish(msg)
            time.sleep(2)

            logger.info(f"📤 已发布头部位置指令到 {HEAD_POSITION_TOPIC} (重试次数: {retry})")
            node.destroy_node()
            return True

        except Exception as e:
            logger.error(f"❌ 发布头部位置指令失败 (重试次数: {retry}): {e}")
            if retry < HEAD_MOVE_RETRY_TIMES - 1:
                time.sleep(HEAD_MOVE_RETRY_INTERVAL)
            continue

    return False


# ===================== 工具函数 =====================
def get_robot_id():
    try:
        if not ROBOT_JSON_PATH.exists():
            logger.error("robot.json file not found at /home/user/robot.json")
            return None
        with open(ROBOT_JSON_PATH, "r", encoding="utf-8") as f:
            data = json.load(f)
            robot_id = data.get("robot_id")
            if not robot_id:
                logger.error("robot_id not found in robot.json")
                return None
            return str(robot_id)
    except Exception as e:
        logger.error(f"Failed to read robot_id from {ROBOT_JSON_PATH}: {e}")
        return None


def upload_map_info(json_file_path: Path, robot_id: str):
    try:
        with open(json_file_path, "rb") as f:
            # files = {"files": (json_file_path.name, f, "application/json")}
            files = {"files": (json_file_path.name, f)}
            data = {"robotId": robot_id}
            response = requests.post(UPLOAD_MAP_INFO_URL, files=files, data=data, timeout=30)
            if response.status_code == 200:
                logger.info(f"✅ Successfully uploaded {json_file_path.name}")
                return True
            else:
                logger.error(
                    f"❌ Upload failed for {json_file_path.name}, "
                    f"status: {response.status_code}, response: {response.text}"
                )
                return False
    except Exception as e:
        logger.error(f"❌ Exception during upload of {json_file_path.name}: {e}")
        return False


def convert_pgm_to_png(pgm_path: Path) -> str:
    try:
        with Image.open(pgm_path) as img:
            if img.mode != 'L':
                img = img.convert('L')
            png_path = pgm_path.with_suffix('.png')
            img.save(png_path, 'PNG')
            return png_path.name
    except Exception as e:
        raise RuntimeError(f"Convert failed for {pgm_path}: {e}")


# ===================== 获取回航点 (tag_0) =====================
def get_home_pose_from_json(json_file_name: str):
    if not json_file_name:
        logger.error("❌ jsonFileName 为空，无法获取回航点")
        return None

    json_path = PGM_TARGET_DIR / json_file_name

    if not json_path.exists():
        logger.error(f"❌ 回航配置文件不存在: {json_path}")
        return None

    try:
        with open(json_path, "r", encoding="utf-8") as f:
            data = json.load(f)
            points = data.get("points", [])
            for pt in points:
                if pt.get("tag") == "tag_0":
                    return {
                        "x": float(pt.get("x", 0)),
                        "y": float(pt.get("y", 0)),
                        "theta": float(pt.get("theta", 0))
                    }
        logger.warning(f"⚠️ 未在 {json_file_name} 中找到 tag_0 点")
        return None
    except Exception as e:
        logger.error(f"❌ 解析回航点失败 ({json_path}): {e}")
        return None

# ===================== 回航充电 =====================
def go_home_for_charging(json_file_name: str, task_id=None, skipped_points=None,
                         cancel_event=None, home_pose=None, photo_stop_event=None):
    """巡检与返航共用调度权；独立低电量请求不得取消其它线程的动作。"""
    owns_lock = cancel_event is None
    if owns_lock:
        if not TASK_DISPATCH_LOCK.acquire(blocking=False):
            return_home_requested.set()
            return False
        current_task_event.clear()
        cancel_event = current_task_event
    try:
        home_pose = home_pose or get_home_pose_from_json(json_file_name)
        if not home_pose:
            if task_id:
                update_task_state(task_id, TASK_STATUS_TIMED_OUT, {
                    'reason_code': 'RETURN_HOME_POSE_MISSING',
                    'reason': 'Charging dock pose is missing.'})
            return False
        previous_mission = dispatch_mission() or {}
        if previous_mission.get('task_id') != task_id:
            previous_mission = {}
        home_started_at = previous_mission.get('home_started_at', time.time())
        home_attempts = previous_mission.get('home_attempts', 0)
        if not isinstance(home_attempts, int) or home_attempts < 0:
            home_attempts = 0
        # 持久化墙钟只用于跨进程计算剩余额度；本轮运行全部使用单调时钟。
        remaining = max(0.0, min(RETURN_HOME_MAX_DURATION_SEC,
            RETURN_HOME_MAX_DURATION_SEC - max(0.0, time.time() - home_started_at)))
        deadline = time.monotonic() + remaining
        mission = {'map': json_file_name, 'home': home_pose, 'task_id': task_id,
                   'remaining': skipped_points or [], 'phase': 'RETURN_HOME',
                   'home_started_at': home_started_at, 'home_attempts': home_attempts,
                   'home_rounds': previous_mission.get('home_rounds', 0)}
        dispatch_mission(mission)
        partial = ({'reason_code': 'PARTIAL_INSPECTION',
                    'reason': 'Uncompleted points: ' + ', '.join(skipped_points)}
                   if skipped_points else None)
        task_result = None
        canceled_attempt = None
        current = query_robot_nav_state() or {}
        if current.get('state') == 'CHARGING' and current.get('charge_signal_active') is True:
            if photo_stop_event is not None:
                photo_stop_event.set()
            if task_id:
                update_task_state(task_id, TASK_STATUS_INTERRUPTED if partial else TASK_STATUS_COMPLETED, partial)
            dispatch_mission(clear=True)
            return True
        while home_attempts < RETURN_HOME_MAX_ATTEMPTS and time.monotonic() < deadline:
            if not wait_navigation_ready(
                    cancel_event, max_wait_time=min(60, max(1, deadline - time.monotonic()))):
                break
            current = query_robot_nav_state() or {}
            if current.get('state') == 'CHARGING' and current.get('charge_signal_active') is True:
                if photo_stop_event is not None:
                    photo_stop_event.set()
                if task_id:
                    update_task_state(task_id, TASK_STATUS_INTERRUPTED if partial else TASK_STATUS_COMPLETED, partial)
                dispatch_mission(clear=True)
                return True
            attempt_id = uuid.uuid4().hex
            home_attempts += 1
            mission.update(home_attempts=home_attempts)
            dispatch_mission(mission)
            canceled_attempt = None
            payload = {'pose': home_pose, 'task_id': str(task_id) if task_id else None,
                       'attempt_id': attempt_id, 'task_kind': 'RETURN_HOME',
                       'partial_failure': partial,
                       'max_duration_sec': min(600.0, max(1.0, deadline - time.monotonic() - 5.0)),
                       'deadline_unix': time.time() + max(0.0, deadline - time.monotonic() - 5.0)}
            response = submit_navigation_request(ROBOT_GO_HOME_URL, payload, cancel_event)
            if response.get('status') != 'success':
                if response.get('error_code') == 'NAVIGATION_SERVICE_UNAVAILABLE':
                    canceled_attempt = attempt_id
                task_result = {'status': 'CANCELED' if cancel_event.is_set() else 'FAILED',
                               'reason_code': response.get('error_code', 'RETURN_HOME_REQUEST_FAILED'),
                               'reason': response.get('error', 'Return-home request rejected.')}
            else:
                if task_id:
                    update_task_state(task_id, TASK_STATUS_RUNNING)
                task_result = wait_robot_arrive(
                    attempt_id, max_wait_time=min(
                        payload['max_duration_sec'] + 3.0, max(1, deadline - time.monotonic())))
                if task_result is None:
                    canceled_attempt = attempt_id
                    try:
                        requests.post(ROBOT_CANCEL_NAV_URL, json={'attempt_id': attempt_id}, timeout=10)
                    except requests.RequestException as error:
                        logger.warning('返航超时取消暂未确认: %s', error)
                    task_result = {'status': 'FAILED', 'reason_code': 'RETURN_HOME_TIMEOUT',
                                   'reason': 'Timed out waiting for return-home result.'}
            if task_result.get('status') == 'SUCCEEDED':
                if photo_stop_event is not None:
                    photo_stop_event.set()
                state = TASK_STATUS_INTERRUPTED if partial else TASK_STATUS_COMPLETED
                if task_id:
                    update_task_state(task_id, state, partial)
                acknowledge_navigation_result(attempt_id)
                dispatch_mission(clear=True)
                return True
            if (photo_stop_event is not None and task_result.get('status') == 'FAILED' and
                    task_result.get('reason_code') == 'LOCAL_MOTION_BLOCKED'):
                current = query_robot_nav_state(attempt_id) or {}
                continuation = (current.get('navigation') or {}).get('continuation') or {}
                result = current.get('task_result') or {}
                if (continuation.get('ready') is True and result.get('attempt_id') == attempt_id and
                        result.get('status') == 'FAILED'):
                    logger.info('返航恢复失败且已确认停稳，停止本轮周期抓拍')
                    photo_stop_event.set()
            acknowledge_navigation_result(attempt_id)
            if (not navigation_failure_recoverable(task_result) or
                    task_result.get('reason_code') == 'LOCAL_MOTION_BLOCKED'):
                break
            logger.warning('返航暂时失败，等待健康恢复后重新接近: %d/%d',
                           home_attempts, RETURN_HOME_MAX_ATTEMPTS)
            if cancel_event.wait(5.0):
                break
        task_result = task_result or {'reason_code': 'NAVIGATION_HEALTH_UNAVAILABLE',
                                     'reason': 'Return home requires stopped motion and healthy navigation.'}
        retryable = (not cancel_event.is_set() and navigation_failure_recoverable(
            {**task_result, 'status': task_result.get('status', 'FAILED')}))
        exhausted = home_attempts >= RETURN_HOME_MAX_ATTEMPTS or time.monotonic() >= deadline
        if retryable and (exhausted or task_result.get('reason_code') == 'LOCAL_MOTION_BLOCKED'):
            # 不原地无限重发；保留任务，必须有稳定的环境变化才重新获得一轮预算。
            mission['home_wait_signature'] = return_home_environment(query_robot_nav_state() or {})
            mission['home_last_failure'] = task_result.get('reason_code')
        dispatch_mission({'map': json_file_name, 'home': home_pose, 'task_id': task_id,
                          'remaining': skipped_points or [],
                          'phase': 'WAITING_HOME' if retryable else 'PROTECTED',
                          'retry_after': time.time() + 30.0,
                          'canceled_attempt': canceled_attempt,
                          'home_started_at': home_started_at,
                          'home_attempts': home_attempts,
                          **{key: value for key, value in mission.items()
                             if key.startswith('home_')}})
        logger.warning('返航等待状态=%s，原因=%s；下一次运动仍须通过实时门控',
                       'WAITING_HOME' if retryable else 'PROTECTED', task_result.get('reason_code'))
        if task_id:
            report = {**task_result, 'status': 'CANCELED' if cancel_event.is_set() else
                      task_result.get('status', 'FAILED')}
            if time.monotonic() >= deadline and not cancel_event.is_set():
                report = {**report, 'status': 'FAILED', 'reason_code': 'RETURN_HOME_BUDGET_TIMEOUT',
                          'reason': 'Return-home total duration was exhausted.'}
            update_task_state(task_id, navigation_cloud_status(report), report)
        return False
    finally:
        try:
            if cancel_event is not None and cancel_event.is_set():
                dispatch_mission(clear=True)
        finally:
            if owns_lock:
                TASK_DISPATCH_LOCK.release()


# ===================== 持久化 ROS2 图像订阅器 =====================
class ImageSubscriber:
    RECOVERY_TRIGGER_SEC = 3.0              #3秒触发一次检测
    RECOVERY_STALE_FRAME_SEC = 5.0          #5秒无新帧，则自动复位    
    RECOVERY_STARTUP_GRACE_SEC = 15.0       #15秒无首帧，则自动复位
    RECOVERY_WATCHDOG_POLL_SEC = 1.0
    RECOVERY_COOLDOWN_SEC = 30.0            #冷却时间
    RECOVERY_RESPONSE_TIMEOUT_SEC = 5.0
    RECOVERY_MAX_ATTEMPTS = 2               #连续最多复位 次数

    def __init__(self):
        self.latest_image_data = None
        self.latest_image_received_at = None
        self.lock = threading.Lock()
        self.recovery_lock = threading.Lock()
        self.recovery_attempts = 0
        self.recovery_exhausted_logged = False
        self.last_recovery_at = float('-inf')
        self.camera_reset_client = None
        self.node = None
        self.executor = None
        self.thread = None
        self.recovery_watchdog_thread = None
        self.running = False
        self.subscriber_started_at = time.monotonic()
        self.first_image_received = False  # 新增：标记是否收到首帧

    def start(self):
        self.running = True
        self.subscriber_started_at = time.monotonic()
        self.thread = threading.Thread(target=self._run_with_reconnect, daemon=True)
        self.thread.start()
        self.recovery_watchdog_thread = threading.Thread(
            target=self._camera_recovery_watchdog, daemon=True)
        self.recovery_watchdog_thread.start()

    def _run_with_reconnect(self):
        while self.running:
            try:
                if not ROS2_AVAILABLE:
                    logger.warning("⚠️ ROS2 不可用，跳过图像订阅")
                    time.sleep(10)
                    continue

                self.node = rclpy.create_node('persistent_image_subscriber')
                with self.lock:
                    self.latest_image_data = None
                    self.latest_image_received_at = None
                    self.subscriber_started_at = time.monotonic()
                self.camera_reset_client = self.node.create_client(
                    Empty, '/camera_upper/camera_upper/hw_reset')

                # === 新增：显式设置 QoS 为 BEST_EFFORT，解决 QoS 不匹配警告 ===
                qos_profile = rclpy.qos.QoSProfile(
                    reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
                    history=rclpy.qos.HistoryPolicy.KEEP_LAST,
                    depth=1,
                )
                # ============================================================

                self.subscription = self.node.create_subscription(
                    CompressedImage,
                    '/camera_upper/camera_upper/color/image_raw/compressed',
                    self._image_callback,
                    qos_profile
                )
                self.executor = rclpy.executors.SingleThreadedExecutor()
                self.executor.add_node(self.node)
                logger.info("📸 持久化 ROS2 图像订阅器已启动")

                self.first_image_received = False
                self.executor.spin()

            except Exception as e:
                logger.error(f"❌ ROS2 图像订阅器异常: {e}")
            finally:
                try:
                    if self.executor:
                        self.executor.shutdown()
                    if self.node:
                        self.node.destroy_node()
                except Exception as ex:
                    logger.error(f"清理图像订阅器节点时出错: {ex}")
                self.node = None
                self.executor = None
                self.camera_reset_client = None
                if self.running:
                    logger.info("⏳ 10秒后重试 ROS2 图像订阅...")
                    time.sleep(10)

    def _image_callback(self, msg):
        with self.lock:
            self.latest_image_data = msg.data
            self.latest_image_received_at = time.monotonic()
            self.recovery_attempts = 0
            self.recovery_exhausted_logged = False

        # 收到第一帧时，自动触发测试抓图
        if not self.first_image_received:
            self.first_image_received = True
            logger.info("✅ 首帧图像已接收！正在执行自动测试抓图...")
            threading.Thread(target=self._test_capture, args=(msg.data,), daemon=True).start()

    def _test_capture(self, image_data):
        """自动测试抓图：保存到 /tmp/ros_test_photo.jpg"""
        try:
            test_path = Path("/tmp/ros_test_photo.jpg")
            with open(test_path, 'wb') as f:
                f.write(image_data)
            if test_path.exists() and test_path.stat().st_size > 0:
                logger.info(f"✅ 自动测试抓图成功！已保存至 {test_path}")
            else:
                logger.error("❌ 自动测试抓图失败：文件为空或未生成")
        except Exception as e:
            logger.error(f"❌ 自动测试抓图异常: {e}")

    def _request_camera_recovery(self):
        if not self.recovery_lock.acquire(blocking=False):
            return False
        try:
            now = time.monotonic()
            if self.recovery_attempts >= self.RECOVERY_MAX_ATTEMPTS:
                if not self.recovery_exhausted_logged:
                    logger.error(
                        "❌ 上相机连续恢复 %d 次仍无新帧，停止自动复位",
                        self.recovery_attempts)
                    self.recovery_exhausted_logged = True
                return False
            if now - self.last_recovery_at < self.RECOVERY_COOLDOWN_SEC:
                return False
            client = self.camera_reset_client
            if client is None or not client.wait_for_service(timeout_sec=1.0):
                logger.error("❌ 上相机硬件复位服务不可用")
                return False

            self.recovery_attempts += 1
            self.last_recovery_at = now
            logger.warning(
                "⚠️ 上相机无新帧，请求硬件复位 (%d/%d)",
                self.recovery_attempts, self.RECOVERY_MAX_ATTEMPTS)
            future = client.call_async(Empty.Request())
            deadline = time.monotonic() + self.RECOVERY_RESPONSE_TIMEOUT_SEC
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.1)
            if not future.done() or future.exception() is not None:
                logger.error("❌ 上相机硬件复位请求失败或超时")
                return False
            logger.info("✅ 上相机硬件复位请求已完成，等待图像流恢复")
            return True
        finally:
            self.recovery_lock.release()

    def _camera_recovery_watchdog(self):
        while self.running:
            now = time.monotonic()
            with self.lock:
                last_frame_at = self.latest_image_received_at
                subscriber_started_at = self.subscriber_started_at
            startup_timeout = (
                last_frame_at is None and
                now - subscriber_started_at >= self.RECOVERY_STARTUP_GRACE_SEC)
            stream_stale = (
                last_frame_at is not None and
                now - last_frame_at >= self.RECOVERY_STALE_FRAME_SEC)
            if startup_timeout or stream_stale:
                self._request_camera_recovery()
            time.sleep(self.RECOVERY_WATCHDOG_POLL_SEC)

    def get_latest_image(self, timeout_sec=15, stop_event=None):
        request_started = time.monotonic()
        recovery_requested = False
        while time.monotonic() - request_started < timeout_sec:
            if stop_event is not None and stop_event.is_set():
                return None
            with self.lock:
                if (
                    self.latest_image_data is not None and
                    self.latest_image_received_at is not None and
                    self.latest_image_received_at >= request_started
                ):
                    return self.latest_image_data
            if (
                not recovery_requested and
                time.monotonic() - request_started >= self.RECOVERY_TRIGGER_SEC
            ):
                recovery_requested = True
                self._request_camera_recovery()
            if stop_event is None:
                time.sleep(0.2)
            elif stop_event.wait(0.2):
                return None
        return None

    def stop(self):
        self.running = False
        if self.executor:
            self.executor.shutdown()
        if self.node:
            self.node.destroy_node()
        if self.thread and self.thread.is_alive():
            self.thread.join(timeout=2)
        if self.recovery_watchdog_thread and self.recovery_watchdog_thread.is_alive():
            self.recovery_watchdog_thread.join(timeout=2)


# 全局图像订阅器实例
ros_image_subscriber = None


# ===================== 拍照并上传 =====================
def take_and_upload_photo(action_id: int, robot_id: str):
    try:
        photo_dir = Path("/tmp/robot_photos")
        photo_dir.mkdir(exist_ok=True)
        photo_path = photo_dir / f"photo_{int(time.time())}_{action_id}.jpg"

        logger.info(f"📸 开始抓取最新 ROS2 图像 (actionId={action_id})")

        if ros_image_subscriber is None:
            logger.error("❌ ROS2 图像订阅器未运行")
            return False

        image_data = ros_image_subscriber.get_latest_image(timeout_sec=15)

        if image_data is None:
            logger.error(f"❌ 抓图超时或无图像数据 (actionId={action_id})")
            return False

        with open(photo_path, 'wb') as f:
            f.write(image_data)

        time.sleep(2)

        if not photo_path.exists() or photo_path.stat().st_size == 0:
            logger.error(f"❌ 生成的照片为空 (actionId={action_id})")
            return False

        with open(photo_path, "rb") as f:
            files = {"files": (photo_path.name, f, "image/jpeg")}
            data = {
                "robotId": robot_id,
                "actionId": str(action_id)
            }
            response = requests.post(JAVA_SEND_PHOTO_URL, files=files, data=data, timeout=30)
            if cloud_response_success(response):
                logger.info(f"✅ 照片上传成功 (actionId={action_id}), response={response.text[:500]}")
                photo_path.unlink(missing_ok=True)
                return True
            else:
                logger.error(f"❌ 照片上传失败 (actionId={action_id}), status={response.status_code}, response={response.text[:500]}, local_file={photo_path}")
                return False

    except Exception as e:
        logger.error(f"❌ 拍照上传异常 (actionId={action_id}): {e}")
        return False


# 巡检过程中随机拍照 start
# ===================== 巡检过程中随机拍照并上传 =====================
def take_inspection_photo(task_id: int, robot_id: str, stop_event):
    try:
        if stop_event.is_set():
            return False
        photo_dir = Path("/tmp/robot_photos")
        photo_dir.mkdir(exist_ok=True)
        photo_name = f"photo_{int(time.time())}.jpg"
        photo_path = photo_dir / f"{uuid.uuid4().hex}_{photo_name}"

        logger.info(f"📸 开始抓取最新 ROS2 图像 (actionId={task_id})")

        if ros_image_subscriber is None:
            logger.error("❌ ROS2 图像订阅器未运行")
            return False

        image_data = ros_image_subscriber.get_latest_image(timeout_sec=15, stop_event=stop_event)

        if stop_event.is_set():
            return False
        if image_data is None:
            logger.error(f"❌ 抓图超时或无图像数据 (actionId={task_id})")
            return False

        with open(photo_path, 'wb') as f:
            f.write(image_data)

        if stop_event.wait(2):
            photo_path.unlink(missing_ok=True)
            return False

        if not photo_path.exists() or photo_path.stat().st_size == 0:
            logger.error(f"❌ 生成的照片为空 (actionId={task_id})")
            return False

        resp = requests.get("http://localhost:2333/current_pose", timeout=10)
        if resp.status_code == 200:
            result = resp.json()
            if result.get("status") == "success":
                 logger.info("✅ 已成功向底层发送指令成功!")
            else:
                logger.error(f"❌  已成功向底层发送指令失败:{result}!")
        else:
            logger.warning(f"⚠️ 底层取消导航返回非200: {resp.status_code} - {resp.text}")

        if stop_event.is_set():
            photo_path.unlink(missing_ok=True)
            return False
        with open(photo_path, "rb") as f:
            files = {"files": (photo_name, f, "image/jpeg")}
            data = {
                "robotId": robot_id,
                "taskId": str(task_id),
                "location": json.dumps(resp.json().get("pose"))
            }
            if stop_event.is_set():
                photo_path.unlink(missing_ok=True)
                return False
            response = requests.post(JAVA_INSPECTION_PHOTO_URL, files=files, data=data, timeout=30)
            if cloud_response_success(response):
                logger.info(f"✅ 照片上传成功 (actionId={task_id}), response={response.text[:500]}")
                photo_path.unlink(missing_ok=True)
                return True
            else:
                logger.error(f"❌ 照片上传失败 (taskId={task_id}), status={response.status_code}, response={response.text[:500]}, local_file={photo_path}")
                return False

    except Exception as e:
        logger.error(f"❌ 拍照上传异常 (taskId={task_id}): {e}")
        return False


def normalize_photo_interval(value):
    """拍照等待间隔为正整数秒；无效值使用默认的 5 秒。"""
    if isinstance(value, str):
        try:
            value = int(value)
        except ValueError:
            value = None
    if type(value) is int and value > 0:
        return value
    logger.warning("无效的 intervalTime=%r，使用默认 5 秒", value)
    return 5


def periodic_upload_worker(task_id: str, robot_id: str, interval_time, stop_event):
    logger.info(f"📸 [后台线程] 启动周期性抓图上传 (Task ID: {task_id})")

    while not stop_event.is_set():
        try:
            success = take_inspection_photo(task_id=task_id, robot_id=robot_id,
                                            stop_event=stop_event)
            if stop_event.is_set():
                break

            if success:
                logger.info(f"✅ [后台线程] 周期性抓图上传成功 (Task ID: {task_id})")
            else:
                logger.warning(f"⚠️ [后台线程] 周期性抓图上传失败或无图像数据")

        except Exception as e:
            logger.error(f"❌ [后台线程] 抓图上传发生异常: {e}")

        if stop_event.wait(interval_time):
            break

    logger.info(f"🛑 [后台线程] 停止周期性抓图上传 (Task ID: {task_id})")


#---------巡检过程中随机拍照----  end ----


# ===================== 音频播放（全局 mixer，不销毁） =====================
def play_audio_from_url(url):
    """
    下载音频并使用全局 pygame.mixer 播放
    - mixer 在程序启动时已全局 init，此处不再 init/quit
    - 使用播放锁防止多个语音消息并发抢占
    - 带超时保护，防止坏文件导致死循环
    """
    if not url:
        logger.error("❌ 播放失败：音频 URL 为空")
        return

    # 如果全局 mixer 没初始化成功（比如没装音频驱动），直接跳过
    if not _mixer_initialized:
        logger.error("❌ pygame.mixer 未初始化，无法播放音频")
        return

    # 同一时间只允许一个线程播放，其余排队等待
    if not _audio_play_lock.acquire(blocking=False):
        logger.warning("⚠️ 已有音频正在播放，跳过本次语音任务")
        return

    temp_filename = None
    try:
        logger.info(f"🔊 开始处理音频播放任务: {url}")

        # 1. 下载音频到临时文件
        with requests.get(url, stream=True, timeout=10) as r:
            r.raise_for_status()
            with tempfile.NamedTemporaryFile(suffix=".mp3", delete=False) as tmp_file:
                for chunk in r.iter_content(chunk_size=8192):
                    tmp_file.write(chunk)
                temp_filename = tmp_file.name

        logger.info(f"✅ 音频下载完成: {temp_filename}，开始播放...")

        # 2. 使用全局 mixer 播放（不再 init/quit）
        pygame.mixer.music.load(temp_filename)
        pygame.mixer.music.play()

        # 3. 等待播放结束（带超时保护）
        start_time = time.time()
        while pygame.mixer.music.get_busy():
            if time.time() - start_time > AUDIO_PLAY_TIMEOUT:
                logger.warning(f"⏰ 音频播放超时（{AUDIO_PLAY_TIMEOUT}秒），强制停止")
                pygame.mixer.music.stop()
                break
            time.sleep(0.5)

        logger.info("✅ 音频播放结束")

    except Exception as e:
        logger.error(f"❌ 播放音频时发生异常: {e}")
    finally:
        # 4. 清理临时文件
        if temp_filename and os.path.exists(temp_filename):
            try:
                os.remove(temp_filename)
            except Exception as e:
                logger.warning(f"⚠️ 清理临时音频文件失败: {e}")

        # 5. 释放播放锁（⚠️ 不 quit mixer！全局共享）
        _audio_play_lock.release()


# ===================== 任务执行核心 =====================
def point_requires_goal_yaw(point):
    required = point.get("requireGoalYaw")
    return required is True if required is not None else bool(point.get("exeAction"))


def navigation_failure_recoverable(result):
    """只有已知点位或瞬时故障可自动继续，硬件中断和未知异常保留停车。"""
    code = result.get('reason_code')
    if result.get('status') == 'INTERRUPTED':
        return code == 'PROCESS_RESTARTED'
    return result.get('status') == 'FAILED' and code in {
        'NAVIGATION_FAILED', 'RECOVERY_EXHAUSTED', 'PLANNER_TIMEOUT',
        'NAV2_DATA_UNAVAILABLE', 'NAV2_SYSTEM_ERROR', 'LOCAL_MOTION_BLOCKED', 'PERSISTENT_OBSTACLE', 'GOAL_UNREACHABLE', 'GOAL_HEADING_BLOCKED', 'GOAL_POSE_BLOCKED', 'NAV2_GOAL_REJECTED',
        'FINALIZE_NO_PROGRESS', 'FINALIZE_NAVIGATION_FAILED', 'FINALIZE_ERROR',
        'NAVIGATION_TIMEOUT', 'NAVIGATION_SERVICE_UNAVAILABLE',
        'NAVIGATION_HEALTH_UNAVAILABLE', 'HEALTH_RECOVERY_EXHAUSTED',
        'SCAN_REFRESH_TIMEOUT', 'FINALIZE_LOCALIZATION_UNAVAILABLE',
        'RETURN_HOME_NAVIGATION_FAILED', 'RETURN_HOME_EXCEPTION', 'DOCK_ARUCO_SEARCH_TIMEOUT',
        'DOCKING_TIMEOUT', 'DOCKING_FAILED', 'DOCKING_LOCALIZATION_FAILED',
        'DOCKING_CLIENT_UNAVAILABLE', 'DOCKING_CANCEL_FAILED',
        'RETURN_HOME_REQUESTED', 'RETURN_HOME_TIMEOUT', 'COSTMAP_REFRESH_TIMEOUT',
        'RECOVERY_ERROR', 'NAV2_CANCEL_TIMEOUT', 'NAVIGATION_REQUEST_REJECTED',
        'POINT_RETRY_EXHAUSTED', 'POINT_HEALTH_TIMEOUT',
        'STOP_NOT_CONFIRMED', 'UNEXPECTED_TRANSLATION',
        'robot_busy', 'localization_not_ready', 'startup_localization_pending', 'relocalization_pending',
    }


def navigation_failure_skippable(result):
    """当前目标受阻或明确拒收时可跳过可选点；下一目标仍经健康交接与安全链。"""
    return result.get('status') == 'FAILED' and result.get('reason_code') in {
        'PERSISTENT_OBSTACLE', 'GOAL_UNREACHABLE', 'GOAL_HEADING_BLOCKED', 'GOAL_POSE_BLOCKED',
        'LOCAL_MOTION_BLOCKED', 'NAV2_GOAL_REJECTED'}


def navigation_failure_waits_for_data(result):
    """系统暂时不可用时保留当前点，不把异常当成目标不可达。"""
    return result.get('status') == 'FAILED' and result.get('reason_code') in {
        'NAV2_DATA_UNAVAILABLE', 'NAV2_SYSTEM_ERROR', 'PLANNER_TIMEOUT',
        'COSTMAP_REFRESH_TIMEOUT', 'SCAN_REFRESH_TIMEOUT', 'NAVIGATION_TIMEOUT',
        'NAVIGATION_SERVICE_UNAVAILABLE', 'NAVIGATION_HEALTH_UNAVAILABLE',
        'HEALTH_RECOVERY_EXHAUSTED', 'FINALIZE_LOCALIZATION_UNAVAILABLE',
        'NAV2_CANCEL_TIMEOUT', 'RECOVERY_ERROR', 'NAVIGATION_FAILED',
        'RECOVERY_EXHAUSTED', 'FINALIZE_NAVIGATION_FAILED',
        'STOP_NOT_CONFIRMED', 'UNEXPECTED_TRANSLATION',
        'FINALIZE_ERROR', 'NAVIGATION_REQUEST_REJECTED', 'robot_busy',
        'localization_not_ready', 'startup_localization_pending', 'relocalization_pending'}


def should_skip_failed_point(point, result):
    return point.get('allowSkip', True) is True and navigation_failure_skippable(result)


def wait_navigation_ready(cancel_event, max_wait_time=60):
    return _wait_navigation_health(cancel_event, max_wait_time) is None


def _wait_navigation_health(cancel_event, max_wait_time, point=None):
    """一次等待只有一个期限。巡检点等待期间同步核对任务归属和返航请求。"""
    deadline = time.monotonic() + max_wait_time
    stable = 0
    reason = 'navigation_unavailable'
    while time.monotonic() < deadline:
        if cancel_event.is_set():
            return 'TASK_CANCELED'
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        state = query_robot_nav_state(timeout=min(10.0, remaining)) or {}
        previous = state.get('task_result') or {}
        if cancel_event.is_set():
            return 'TASK_CANCELED'
        if previous.get('reason_code') == 'EMERGENCY_STOP':
            return 'EMERGENCY_STOP'
        if point is not None:
            # 拒收时仍会返回上一轮的终态，只有正在执行的其他任务才算接管。
            if (state.get('nav_task_active') is True and previous.get('status') == 'RUNNING' and
                    previous.get('task_id') is not None and
                    str(previous['task_id']) != str(point.get('task_id'))):
                return 'TASK_OWNERSHIP_CHANGED'
            if return_home_requested.is_set():
                return 'RETURN_HOME_REQUESTED'
        continuation = (state.get('navigation') or {}).get('continuation') or {}
        reason = continuation.get('reason') or 'navigation_not_confirmed'
        stable = stable + 1 if continuation.get('ready') is True else 0
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        if stable >= 2:
            return None
        if cancel_event.wait(min(1.0, remaining)):
            return 'TASK_CANCELED'
    logger.error('等待动作结束及导航健康恢复超时，保留保护停车，最后原因=%s', reason)
    return 'POINT_HEALTH_TIMEOUT'



@contextmanager
def dispatch_store():
    """本地保存待确认结果与最新云端状态，网络失败不丢失整轮结果。"""
    db = sqlite3.connect(DISPATCH_DB_PATH, timeout=10)
    try:
        with db:
            db.execute('CREATE TABLE IF NOT EXISTS consumed_results (attempt_id TEXT PRIMARY KEY)')
            db.execute('CREATE TABLE IF NOT EXISTS pending_reports (task_id TEXT PRIMARY KEY, payload TEXT NOT NULL)')
            db.execute('CREATE TABLE IF NOT EXISTS active_mission (id INTEGER PRIMARY KEY CHECK (id=1), payload TEXT NOT NULL)')
            yield db
    finally:
        db.close()


def dispatch_mission(value=None, clear=False):
    """只保留当前整轮检查点，重启后不重放可能已经执行过的点位动作。"""
    with dispatch_store() as db:
        if clear:
            db.execute('DELETE FROM active_mission')
        elif value is not None:
            db.execute('INSERT OR REPLACE INTO active_mission VALUES (1, ?)',
                       (json.dumps(value, ensure_ascii=False),))
        row = db.execute('SELECT payload FROM active_mission WHERE id=1').fetchone()
        return json.loads(row[0]) if row else None


def return_home_environment(state):
    """仅使用新鲜观测和实际数据链状态，不用时间戳变化触发新一轮运动。"""
    health = (state.get('navigation') or {}).get('health') or {}
    signature = health.get('obstacle_signature')
    age = health.get('scan_age_sec')
    message_age = health.get('scan_message_age_sec')
    if (not isinstance(signature, list) or len(signature) != 12 or
            not all(isinstance(v, int) and -1 <= v <= 16 for v in signature) or
            not isinstance(age, (int, float)) or not 0 <= age <= 1.0 or
            not isinstance(message_age, (int, float)) or not -0.05 <= message_age <= 1.0):
        return None
    # 停发指令会改变安全提示，只有障碍观测或数据健康变化才能重开运动预算。
    return {'obstacles': list(signature),
            'data_ready': (health.get('nav2_data') or {}).get('ready') is True,
            'blocked_motion_clear': health.get('blocked_motion_clear')}


def resume_interrupted_dispatch():
    """启动时已占住调度锁；核对遗留动作后提前回桩，避免重复执行业务动作。"""
    global RETURN_HOME_CHANGE_CONFIRMATION
    try:
        mission = dispatch_mission()
        if not mission:
            return
        if mission.get('phase') == 'PROTECTED':
            state = query_robot_nav_state() or {}
            result = state.get('task_result') or {}
            # 升级后重核对旧分类，只有同一任务的已知瞬时故障可恢复返航。
            if (not mission.get('task_id') or
                    str(result.get('task_id')) != str(mission.get('task_id')) or
                    not navigation_failure_recoverable(result)):
                return
        if mission.get('phase') == 'INSPECTION' and not mission.get('remaining'):
            mission['remaining'] = ['PROCESS_RESTARTED']
        mission['phase'] = 'WAITING_HOME'
        mission['retry_after'] = time.time() + 30.0
        dispatch_mission(mission)
        state = query_robot_nav_state()
        if state is None:
            if not wait_navigation_ready(current_task_event):
                return
            state = query_robot_nav_state() or {}
        result = state.get('task_result') or {}
        if result and str(result.get('task_id')) != str(mission.get('task_id')):
            logger.warning('当前任务已变更，不接管旧任务遗留动作')
            dispatch_mission(clear=True)
            return
        if result.get('status') == 'RUNNING':
            result = wait_robot_arrive(result['attempt_id'], max_wait_time=1200) or {}
        internal_cancel = result.get('attempt_id') and result.get('attempt_id') == mission.get('canceled_attempt')
        if ((result.get('status') == 'CANCELED' and not internal_cancel) or
                result.get('reason_code') == 'EMERGENCY_STOP'):
            dispatch_mission(clear=True)
            return
        if (result.get('status') in {'FAILED', 'INTERRUPTED'} and
                not navigation_failure_recoverable(result)):
            mission['phase'] = 'PROTECTED'
            dispatch_mission(mission)
            logger.error('恢复任务保留保护状态，原因=%s', result.get('reason_code'))
            return
        if ('home_wait_signature' in mission and not (
                state.get('state') == 'CHARGING' and state.get('charge_signal_active') is True)):
            state = query_robot_nav_state() or {}
            continuation = (state.get('navigation') or {}).get('continuation') or {}
            changed = return_home_environment(state)
            unchanged = changed == mission['home_wait_signature']
            if (mission.get('home_last_failure') == 'LOCAL_MOTION_BLOCKED' and
                    changed is not None and mission['home_wait_signature'] is not None):
                # 局部运动受阻时，数据链短暂抖动不能代替障碍变化。
                unchanged = changed.get('blocked_motion_clear') is not True
                # 只确认原受阻动作已安全，远处距离桶波动不能重开返航预算。
                changed = {'data_ready': changed['data_ready'],
                           'blocked_motion_clear': changed.get('blocked_motion_clear')}
            if (continuation.get('ready') is not True or changed is None or
                    changed.get('data_ready') is not True or unchanged):
                RETURN_HOME_CHANGE_CONFIRMATION = None
                mission['retry_after'] = time.time() + 30.0
                dispatch_mission(mission)
                return
            confirmation = RETURN_HOME_CHANGE_CONFIRMATION
            if (confirmation is None or confirmation[0] != mission.get('task_id') or
                    confirmation[1] != changed):
                RETURN_HOME_CHANGE_CONFIRMATION = (mission.get('task_id'), changed, time.monotonic())
                mission['retry_after'] = time.time() + 3.0
                dispatch_mission(mission)
                return
            if time.monotonic() - confirmation[2] < 3.0:
                return
            RETURN_HOME_CHANGE_CONFIRMATION = None
            mission.pop('home_wait_signature', None)
            mission.update(home_attempts=0, home_started_at=time.time(),
                           home_rounds=mission.get('home_rounds', 0) + 1)
            dispatch_mission(mission)
        logger.warning('恢复未完成任务的返航，核对旧动作且不重放点位动作')
        go_home_for_charging(mission['map'], task_id=mission.get('task_id'),
                             skipped_points=mission.get('remaining') or [],
                             cancel_event=current_task_event, home_pose=mission['home'])
    except Exception:
        logger.exception('恢复返航暂未完成，保留本地检查点')
    finally:
        TASK_DISPATCH_LOCK.release()


def navigation_result_consumed(attempt_id):
    with dispatch_store() as db:
        return db.execute('SELECT 1 FROM consumed_results WHERE attempt_id=?', (attempt_id,)).fetchone() is not None


def send_pending_task_updates(task_id=None):
    """每单仅补报最新状态，避免旧进度在终态之后覆盖整单结果。"""
    with TASK_REPORT_LOCK:
        with dispatch_store() as db:
            rows = db.execute('SELECT task_id, payload FROM pending_reports' +
                              (' WHERE task_id=?' if task_id else ''),
                              (str(task_id),) if task_id else ()).fetchall()
        success = True
        for report_id, payload in rows:
            try:
                response = requests.post(UPDATE_TASK_STATE_URL, json=json.loads(payload), timeout=5)
                if not cloud_response_success(response):
                    success = False
                    continue
                with dispatch_store() as db:
                    db.execute('DELETE FROM pending_reports WHERE task_id=? AND payload=?', (report_id, payload))
            except requests.RequestException as error:
                logger.warning('云端任务状态暂未送达，保留重试: %s', error)
                success = False
        return success


def acknowledge_navigation_result(attempt_id):
    """确认响应丢失不结束调度，原结果继续保留供后台补报。"""
    if not attempt_id:
        logger.warning("结果确认缺少 attempt_id，已跳过")
        return False
    with dispatch_store() as db:
        db.execute('INSERT OR IGNORE INTO consumed_results VALUES (?)', (attempt_id,))
    for attempt in range(3):
        try:
            response = requests.post(ROBOT_ACK_TASK_RESULT_URL,
                                     json={'attempt_id': attempt_id}, timeout=10)
            if response.status_code == 200:
                with dispatch_store() as db:
                    db.execute('DELETE FROM consumed_results WHERE attempt_id=?', (attempt_id,))
                return True
        except requests.RequestException as error:
            logger.warning('结果确认暂时失败 (%s): %s', attempt_id, error)
        if attempt < 2:
            time.sleep(0.5)
    logger.warning('结果确认延后处理: %s', attempt_id)
    return False


def execute_navigation_point(nav_data, cancel_event):
    """系统故障等待恢复后有限重试同一目标，每次真正重试使用新的尝试编号。"""
    payload = dict(nav_data)
    attempt = 0
    while attempt < NAVIGATION_POINT_MAX_ATTEMPTS:
        if cancel_event.is_set():
            return {'status': 'CANCELED', 'reason_code': 'TASK_CANCELED', 'attempt_id': payload['attempt_id']}
        if return_home_requested.is_set():
            return {'status': 'FAILED', 'reason_code': 'RETURN_HOME_REQUESTED', 'attempt_id': payload['attempt_id']}
        attempt += 1
        result = _execute_navigation_point_once(payload, cancel_event)
        result.setdefault('attempt_id', payload['attempt_id'])
        if not navigation_failure_waits_for_data(result):
            return result
        if result.get('accepted') is not False:
            acknowledge_navigation_result(payload['attempt_id'])
        if attempt >= NAVIGATION_POINT_MAX_ATTEMPTS:
            last_reason_code = result.get('reason_code')
            logger.error('点位 %s 连续尝试 %s 次仍失败，停止本轮巡检并准备返航：%s',
                         payload.get('task_point_name'), attempt, last_reason_code)
            return {**result,
                    'reason_code': 'POINT_RETRY_EXHAUSTED',
                    'reason': f'Point navigation failed after {attempt} attempts; last failure: {last_reason_code}.',
                    'last_reason_code': last_reason_code,
                    'attempt_count': attempt}
        logger.warning('点位 %s 等待导航数据恢复，暂不跳点：%s，详情=%s',
                       payload.get('task_point_name'), result.get('reason_code'), result.get('reason'))
        failure = _wait_navigation_health(cancel_event, 60, point=payload)
        if failure:
            status = 'FAILED'
            if failure == 'TASK_CANCELED':
                status = 'CANCELED'
            elif failure in {'EMERGENCY_STOP', 'TASK_OWNERSHIP_CHANGED'}:
                status = 'INTERRUPTED'
            reason = {
                'POINT_HEALTH_TIMEOUT': '等待停稳及导航健康恢复超过60秒',
                'TASK_CANCELED': '巡检已取消',
                'TASK_OWNERSHIP_CHANGED': '任务已被接管',
                'RETURN_HOME_REQUESTED': '已请求提前返航',
                'EMERGENCY_STOP': '硬件保护触发',
            }[failure]
            return {**result, 'status': status, 'reason_code': failure,
                    'reason': f"{reason}，此前故障={result.get('reason_code')}",
                    'last_reason_code': result.get('reason_code'), 'attempt_count': attempt}
        payload = {**payload, 'attempt_id': uuid.uuid4().hex}


def _execute_navigation_point_once(nav_data, cancel_event):
    """响应丢失复用同一尝试；超时只取消本段，随后由健康门控决定是否继续。"""
    response = submit_navigation_request(ROBOT_NAV_URL, nav_data, cancel_event)
    if response.get('status') != 'success':
        return {'status': 'CANCELED' if response.get('error_code') == 'TASK_CANCELED' else 'FAILED',
                'accepted': False,
                'reason_code': response.get('error_code', 'NAVIGATION_REQUEST_REJECTED'),
                'reason': response.get('error', 'Navigation request rejected.')}
    result = wait_robot_arrive(nav_data['attempt_id'])
    if result is not None:
        return result
    try:
        requests.post(ROBOT_CANCEL_NAV_URL,
                      json={'attempt_id': nav_data['attempt_id']}, timeout=10)
        result = wait_robot_arrive(nav_data['attempt_id'], max_wait_time=30)
        if result and result.get('status') != 'CANCELED':
            return result
    except requests.RequestException as error:
        logger.warning('超时后的指定动作取消尚未确认: %s', error)
    return {'status': 'CANCELED' if cancel_event.is_set() else 'FAILED',
            'reason_code': 'TASK_CANCELED' if cancel_event.is_set() else 'NAVIGATION_TIMEOUT',
            'reason': 'Timed out waiting for the correlated navigation result.'}


def submit_navigation_request(url, payload, cancel_event=None):
    """有限重试暂时性拒绝；响应丢失时先核对同一尝试，重发保持原编号。"""
    def stop_pending(result):
        if result.get('error_code') in {'TASK_CANCELED', 'NAVIGATION_SERVICE_UNAVAILABLE'}:
            try:
                requests.post(ROBOT_CANCEL_NAV_URL,
                              json={'attempt_id': payload['attempt_id']}, timeout=10)
            except requests.RequestException as error:
                logger.error('指定尝试的取消未获确认: %s', error)
        return result

    retry_codes = {'NAV2_DATA_UNAVAILABLE', 'localization_not_ready', 'startup_localization_pending',
                   'relocalization_pending', 'robot_busy'}
    last_result = {'error_code': 'NAVIGATION_SERVICE_UNAVAILABLE',
                   'error': 'Navigation service did not respond.'}
    for attempt in range(4):
        if cancel_event is not None and cancel_event.is_set():
            return stop_pending({'error_code': 'TASK_CANCELED', 'error': 'Task canceled.'})
        try:
            response = requests.post(url, json=payload, timeout=30)
            result = response.json()
            if not isinstance(result, dict):
                raise ValueError('Navigation response is not an object')
            if response.status_code == 200 and result.get('status') == 'success':
                return result
            last_result = result
            if not (result.get('retryable') is True and
                    result.get('error_code') in retry_codes):
                return result
        except (requests.RequestException, ValueError) as error:
            last_result = {'error_code': 'NAVIGATION_SERVICE_UNAVAILABLE', 'error': str(error)}
            try:
                response = requests.get(
                    ROBOT_NAV_STATE_URL, params={'attempt_id': payload['attempt_id']}, timeout=10)
                result = response.json().get('task_result') or {}
                if (response.status_code == 200 and
                        result.get('attempt_id') == payload['attempt_id']):
                    return {'status': 'success', 'accepted': True, 'task_result': result}
            except (requests.RequestException, ValueError):
                pass
        if attempt < 3:
            if cancel_event is None:
                time.sleep(2.0 * (attempt + 1))
            elif cancel_event.wait(2.0 * (attempt + 1)):
                return stop_pending({'error_code': 'TASK_CANCELED', 'error': 'Task canceled.'})
    return stop_pending(last_result)


def dispatch_robot_tasks(task_points, taskId, interval_time=5):
    global current_task_event
    global TASK_DISPATCH_LOCK

    if not task_points:
        return
    interval_time = normalize_photo_interval(interval_time)
    if not TASK_DISPATCH_LOCK.acquire(blocking=False):
        logger.warning("⚠️ 有其他任务正在调度，拒绝并发执行，返回 409")
        return

    current_task_event.clear()  # 重置取消标志
    return_home_requested.clear()
    photo_stop_event = threading.Event()

    logger.info(f"🚀 任务来了:--------> {task_points} ")

    try:
        # ==================== 前置检查：等待机器人就绪 ====================
        nav_state_url = ROBOT_NAV_STATE_URL
        depth_status_url = ROBOT_DEPTH_STATUS_URL
        check_interval = 30  # 每30秒请求一次
        max_attempts = 12    # 最多请求12次

        logger.info("🔍 开始前置检查：等待机器人就绪（nav_state + depth_obstacle_status）...")
        attempt = 0
        while attempt < max_attempts:
            attempt += 1
            logger.info(f"🔄 前置检查第 {attempt}/{max_attempts} 次请求...")

            # 检查是否被取消
            if current_task_event.is_set():
                logger.info("🛑 前置检查期间任务被取消，退出")
                if taskId:
                    update_task_state(taskId, TASK_STATUS_DELETED)
                return

            # 并行请求两个接口
            nav_ok = False
            depth_ok = False

            try:
                nav_resp = requests.get(nav_state_url, timeout=10)
                if nav_resp.status_code == 200:
                    nav_data = nav_resp.json()
                    is_busy = nav_data.get("is_busy", True)
                    robot_state = nav_data.get("state")
                    pending = nav_data.get("task_result") or {}
                    if pending and pending.get("status") != "RUNNING" and not pending.get("acknowledged", True):
                        report_pending_task_result(nav_data)
                        nav_data = query_robot_nav_state() or nav_data
                        robot_state = nav_data.get("state")
                    nav_task_active = nav_data.get("nav_task_active", False)
                    if robot_state in ("IDLE", "CHARGING", "ERROR") and not nav_task_active:
                        nav_ok = True
                        logger.info(f"✅ nav_state 检查通过: is_busy=False")
                    else:
                        logger.info(f"⏳ nav_state 未就绪: is_busy={is_busy}")
                else:
                    logger.info(f"⏳ nav_state 返回非200: {nav_resp}")
            except Exception as e:
                logger.info(f"⏳ nav_state 请求异常: {e}")

            try:
                depth_resp = requests.get(depth_status_url, timeout=10)
                if depth_resp.status_code == 200:
                    depth_data = depth_resp.json()
                    status = depth_data.get("status", "")
                    if status == "success":
                        depth_ok = True
                        logger.info(f"✅ depth_obstacle_status 检查通过: status=success")
                    else:
                        logger.info(f"⏳ depth_obstacle_status 未就绪: status={depth_data}")
                else:
                    logger.info(f"⏳ depth_obstacle_status 返回非200: {depth_resp}")
            except Exception as e:
                logger.info(f"⏳ depth_obstacle_status 请求异常: {e}")

            # 两个条件都满足才继续
            # if nav_ok and depth_ok:
            if nav_ok :
                logger.info("✅ 前置检查通过，两个接口均就绪，开始执行任务")
                break

            # 还有剩余次数，等待后重试
            if attempt < max_attempts:
                logger.info(f"⏳ 条件未全部满足，{check_interval} 秒后重试...")
                # 使用 sleep 并定期检查取消标志
                for _ in range(check_interval):
                    if current_task_event.is_set():
                        logger.info("🛑 前置检查等待期间任务被取消，退出")
                        if taskId:
                            update_task_state(taskId, TASK_STATUS_DELETED)
                        return
                    time.sleep(1)
        else:
            # 达到最大尝试次数仍未满足条件
            logger.error(f"❌ 前置检查失败：已请求 {max_attempts} 次，机器人仍未就绪，清除本次任务")
            if taskId:
                update_task_state(taskId, TASK_STATUS_TIMED_OUT, {"reason_code": "ROBOT_NOT_READY", "reason": "Robot did not enter an executable state before the readiness timeout."})
            return

        # ==================== 前置检查结束，继续正常任务流程 ====================

        with open(ROBOT_JSON_PATH, 'r', encoding='utf-8') as robot_file:
            mission_map = json.load(robot_file).get('jsonFileName')
        mission_home = get_home_pose_from_json(mission_map) if mission_map else None
        if not mission_home:
            if taskId:
                update_task_state(taskId, TASK_STATUS_TIMED_OUT, {
                    'reason_code': 'RETURN_HOME_POSE_MISSING',
                    'reason': 'Charging dock must be configured before departure.'})
            return

        robot_id = get_robot_id()
        if not robot_id:
            logger.error("❌ 无法获取 robot_id，无法执行任务")
            if taskId:
                update_task_state(taskId, TASK_STATUS_TIMED_OUT, {
                    'reason_code': 'ROBOT_ID_MISSING', 'reason': 'Robot ID is not configured.'})
            return

        logger.info(f"🚀 开始调度 {len(task_points)} 个任务点")

        if taskId:
            update_task_state(taskId, TASK_STATUS_RUNNING)
        else:
            logger.warning("⚠️ 未找到 taskId，无法更新任务状态")

        #---------随机拍照------------
        logger.info("🚀 任务开始，启动后台周期性抓图...")
        threading.Thread(target=periodic_upload_worker,
                         args=(taskId, robot_id, interval_time, photo_stop_event),
                         daemon=True).start()
        #--------------随机拍照 end---------------

        skipped_points = []
        work = list(enumerate(task_points, start=1))
        while work:
            if current_task_event.is_set():
                if taskId:
                    update_task_state(taskId, TASK_STATUS_DELETED)
                return
            idx, point = work.pop(0)
            # 🔴 检查是否被取消
            if current_task_event.is_set():
                logger.info("🛑 任务已被用户取消，停止执行后续点位")
                if taskId:
                    update_task_state(taskId, TASK_STATUS_DELETED)
                return

            if return_home_requested.is_set():
                skipped_points.append(point.get('pointName') or f'point_{idx}')
                skipped_points.extend(p.get('pointName') or f'point_{i}' for i, p in work)
                break

            logger.info(
                f"🚀 ------------{idx}-----{len(task_points)} --------任务是什么 {point}-----------------------------")
            pose = {
                "x": point.get("x"),
                "y": point.get("y"),
                "theta": point.get("theta"),
                "require_goal_yaw": point_requires_goal_yaw(point),
            }
            point_name = point.get("pointName") or f"point_{idx}"
            attempt_id = uuid.uuid4().hex
            nav_data = {
                "pose": pose,
                "task_id": str(taskId) if taskId else None,
                "task_point_index": idx,
                "task_point_name": point_name,
                "attempt_id": attempt_id,
                "task_kind": "NAVIGATION",
            }
            logger.info(f"\n===== 执行第 {idx} 个任务点: {point_name} =====")
            dispatch_mission({'map': mission_map, 'home': mission_home, 'task_id': taskId,
                              'remaining': skipped_points + [p.get('pointName') or f'point_{i}'
                                  for i, p in [(idx, point)] + work],
                              'phase': 'INSPECTION'})
            logger.info(f"📡 下发导航指令: {json.dumps(pose, indent=2)}")

            task_result = execute_navigation_point(nav_data, current_task_event)
            attempt_id = task_result.get('attempt_id') or attempt_id
            task_result['task_point_index'] = idx
            task_result['task_point_name'] = point_name
            if current_task_event.is_set() or task_result.get('status') == 'CANCELED':
                photo_stop_event.set()
                if taskId:
                    update_task_state(taskId, TASK_STATUS_DELETED, task_result)
                acknowledge_navigation_result(attempt_id)
                return
            if task_result.get('status') != 'SUCCEEDED':
                if ((navigation_failure_skippable(task_result) or
                     task_result.get('reason_code') == 'RETURN_HOME_REQUESTED') and
                        wait_navigation_ready(current_task_event)):
                    acknowledge_navigation_result(attempt_id)
                    skipped_points.append(point_name)
                    if (should_skip_failed_point(point, task_result) and
                            not return_home_requested.is_set()):
                        logger.warning('点位 %s 持续受阻，跳过该点并继续后续路线', point_name)
                        continue
                    skipped_points.extend(p.get('pointName') or f'point_{i}' for i, p in work)
                    logger.warning('停止剩余巡检并提前返航: %s', point_name)
                    break
                if current_task_event.is_set():
                    photo_stop_event.set()
                    if taskId:
                        update_task_state(taskId, TASK_STATUS_DELETED, task_result)
                    acknowledge_navigation_result(attempt_id)
                    return
                # 原巡检结束，后续检查点只负责核对并尝试返航。
                photo_stop_event.set()
                mission = dispatch_mission()
                if mission:
                    mission['phase'] = 'WAITING_HOME' if navigation_failure_recoverable(task_result) else 'PROTECTED'
                    mission['retry_after'] = time.time() + 30.0
                    if task_result.get('reason_code') in {
                            'RETURN_HOME_REQUESTED', 'NAVIGATION_TIMEOUT', 'NAVIGATION_SERVICE_UNAVAILABLE'}:
                        mission['canceled_attempt'] = attempt_id
                    dispatch_mission(mission)
                    logger.warning('点位 %s 停止后续调度：原因=%s，检查点=%s',
                                   point_name, task_result.get('reason_code'), mission['phase'])
                if taskId:
                    update_task_state(taskId, navigation_cloud_status(task_result), task_result)
                acknowledge_navigation_result(attempt_id)
                return

            if taskId and not update_task_state(taskId, TASK_STATUS_RUNNING, point=task_result):
                logger.warning('点位 %s 云端进度上报失败，继续本地任务', point_name)
            acknowledge_navigation_result(attempt_id)
            if return_home_requested.is_set():
                if point.get('exeAction'):
                    skipped_points.append(point_name)
                skipped_points.extend(p.get('pointName') or f'point_{i}' for i, p in work)
                break

            exe_actions = point.get("exeAction", [])
            for action_item in exe_actions:
                # 🔴 再次检查取消（动作执行前）
                if current_task_event.is_set():
                    logger.info("🛑 任务在动作执行前被取消")
                    if taskId:
                        update_task_state(taskId, TASK_STATUS_DELETED)
                    return

                action = action_item.get("action")
                action_id = action_item.get("actionId")

                # 拍照前看看要不要执行一下头部动作

                move_x = action_item.get("x")
                move_y = action_item.get("y")

                if action == 1:
                    head_position_unchanged = False
                    if move_x is not None and move_y is not None:
                        try:
                            # 转换为整数（确保参数类型正确）
                            move_x_int = int(move_x)
                            move_y_int = int(move_y)
                            head_position_unchanged = (
                                move_x_int == GlobalConfig.h_total_travel and
                                move_y_int == GlobalConfig.v_total_travel)
                            if head_position_unchanged:
                                logger.info(
                                    f"头部目标位置与初始位置一致 "
                                    f"(x={move_x_int}, y={move_y_int})，跳过运动和等待")
                            else:
                                logger.info(f"🦾 准备执行头部运动: x={move_x_int}, y={move_y_int}")
                                publish_success = publish_head_position(move_x_int, move_y_int)

                                if publish_success:
                                    logger.info(f"⌛ 等待 {HEAD_MOVE_DELAY} 秒让头部完成运动...")
                                    time.sleep(HEAD_MOVE_DELAY)
                                    logger.info("✅ 头部运动完成")
                                else:
                                    logger.error("❌ 头部运动指令发布失败，跳过头部运动")

                        except ValueError as e:
                            logger.error(f"❌ 头部位置参数转换失败 - x:{move_x}, y:{move_y}: {e}")
                        except Exception as e:
                            logger.error(f"❌ 执行头部运动时发生异常: {e}")

                    logger.info(f"📸 执行动作 [拍照并上传] (actionId={action_id})")
                    time.sleep(1)
                    take_and_upload_photo(action_id, robot_id)
                    if not head_position_unchanged:
                        # 头部回正
                        logger.info(f"📸 执行动作头部回正")

                        v_center = GlobalConfig.v_total_travel
                        h_center = GlobalConfig.h_total_travel

                        if v_center == 0 and h_center == 0:
                            logger.warning("⚠️ 全局行程变量为0，使用默认兜底值进行头部回正")
                            v_center, h_center = 41200, 19440  # 或者你原本的默认逻辑

                        publish_head_position(h_center, v_center)
                elif action in (2, 3, 4, 5):
                    logger.info(f"⏸️ 执行动作 [停留]")
                    time.sleep(1)
                else:
                    logger.warning(f"⚠️ 未知 action 类型: {action}")

            logger.info(f"✅ 第 {idx} 个任务点完成\n")

        logger.info('本轮巡检处理结束，进入返航流程')

        if not current_task_event.is_set():
            go_home_for_charging(mission_map, task_id=taskId,
                                 skipped_points=skipped_points,
                                 cancel_event=current_task_event, home_pose=mission_home,
                                 photo_stop_event=photo_stop_event)
    except Exception as error:
        logger.exception('任务调度异常，核对运动状态后尝试返航')
        if taskId:
            update_task_state(taskId, TASK_STATUS_DELETED if current_task_event.is_set()
                              else TASK_STATUS_TIMED_OUT, {
                'reason_code': 'DISPATCH_ERROR', 'reason': str(error)})
        mission = dispatch_mission()
        if mission and mission.get('phase') != 'PROTECTED':
            mission['phase'] = 'WAITING_HOME'
            mission['retry_after'] = time.time() + 30.0
            dispatch_mission(mission)
        if not current_task_event.is_set() and wait_navigation_ready(current_task_event):
            if 'mission_home' in locals() and mission_home:
                go_home_for_charging(mission_map, task_id=taskId,
                                     skipped_points=['DISPATCH_ERROR'],
                                     cancel_event=current_task_event, home_pose=mission_home,
                                     photo_stop_event=photo_stop_event)
    finally:
        photo_stop_event.set()
        try:
            if current_task_event.is_set():
                dispatch_mission(clear=True)
        finally:
            TASK_DISPATCH_LOCK.release()
        logger.info('本轮巡检及返航调度结束，释放调度锁')


# ===================== 更新任务状态 =====================
def cloud_response_success(response):
    if response.status_code != 200:
        return False
    try:
        result = response.json()
    except ValueError:
        return False
    if not isinstance(result, dict) or result.get("success") is False:
        return False
    return str(result.get("code")) in ("0", "200") and result.get("success") is True


def navigation_cloud_status(result):
    """将关联动作结果转换为云端状态，保留整轮完成与单点进度的区别。"""
    status = result.get('status')
    reason_code = result.get('reason_code')
    if status == 'CANCELED' or reason_code in {
            'EMERGENCY_STOP', 'TASK_CANCELED', 'localization_not_trusted'}:
        return TASK_STATUS_DELETED
    if status == 'INTERRUPTED' or result.get('reason_code') in {
            'TASK_OWNERSHIP_CHANGED', 'PROCESS_RESTARTED'}:
        return TASK_STATUS_TIMED_OUT
    if status == 'FAILED':
        # 业务约定：途中失败停驶且未确认返航成功，统一显示超时。
        return TASK_STATUS_TIMED_OUT
    if status == 'SUCCEEDED':
        if result.get('task_kind') == 'RETURN_HOME':
            return TASK_STATUS_INTERRUPTED if result.get('partial_failure') else TASK_STATUS_COMPLETED
        return TASK_STATUS_RUNNING if result.get('task_kind') == 'NAVIGATION' else None
    if status == 'RUNNING':
        return TASK_STATUS_RUNNING
    return None


def update_task_state(task_id: str, state: int, failure=None, point=None):
    if not task_id:
        logger.warning("⚠️ task_id 为空，跳过状态更新")
        return False

    if type(state) is not int or state not in TASK_STATUS_NAMES:
        logger.error('拒绝未知云端任务状态: taskId=%s state=%s', task_id, state)
        return False
    try:
        logger.info('云端任务状态: taskId=%s taskStatus=%s (%s)',
                    task_id, state, TASK_STATUS_NAMES[state])
        payload = {"taskId": task_id, "taskStatus": state}
        point = point or failure or {}
        if point.get("task_point_index") is not None:
            payload["taskPointIndex"] = point["task_point_index"]
        if point.get("task_point_name"):
            payload["pointName"] = point["task_point_name"]
        if failure:
            payload["failureCode"] = failure.get("reason_code") or "NAVIGATION_FAILED"
            payload["failureReason"] = failure.get("reason") or "Navigation did not complete."
        with TASK_REPORT_LOCK:
            with dispatch_store() as db:
                db.execute('INSERT OR REPLACE INTO pending_reports VALUES (?, ?)',
                           (str(task_id), json.dumps(payload, ensure_ascii=False)))
            return send_pending_task_updates(task_id)
    except Exception as e:
        logger.error(f"❌ 更新任务状态异常 (taskId={task_id}): {e}")
        return False


# ===================== 机器人状态查询 =====================
def query_robot_nav_state(attempt_id=None, timeout=10):
    try:
        response = requests.get(ROBOT_NAV_STATE_URL, timeout=timeout,
                                **({'params': {'attempt_id': attempt_id}} if attempt_id else {}))
        if response.status_code == 200:
            nav_state = response.json()
            result = nav_state.get("task_result") or {}
            recovery = (nav_state.get("navigation") or {}).get("recovery") or {}
            charge_age = nav_state.get("charge_signal_age_sec")
            charge_note = None
            if nav_state.get("charge_signal_active") is True:
                if charge_age is None:
                    charge_note = '充电事件时间未知，不能单凭CHARGING确认本次回桩'
                elif charge_age > 2.0:
                    charge_note = '历史充电事件，不能单凭CHARGING确认本次回桩'
            summary = {
                "current": {
                    "state": nav_state.get("state"),
                    "is_busy": nav_state.get("is_busy"),
                    "nav_task_active": nav_state.get("nav_task_active"),
                    "docking_status": nav_state.get("docking_status"),
                    "charge_signal_active": nav_state.get("charge_signal_active"),
                    "charge_note": charge_note,
                    "recovery": {key: recovery.get(key) for key in ("state", "reason")},
                    "dock_departure_pending": nav_state.get("dock_departure_pending"),
                    "navigation_phase": (nav_state.get("navigation") or {}).get("phase"),
                },
                "latest_task_result": {
                    key: result.get(key) for key in (
                        "task_id", "attempt_id", "task_kind", "status",
                        "task_point_index", "task_point_name", "reason_code",
                        "reason", "acknowledged", "departure", "last_motion_failure",
                        "failure_summary", "motion_feedback_warnings")
                } if result else None,
            }
            now = time.monotonic()
            previous = getattr(query_robot_nav_state, '_last_summary', None)
            if (summary != previous or
                    now - getattr(query_robot_nav_state, '_last_summary_time', 0.0) >= 60.0):
                query_robot_nav_state._last_summary = summary
                query_robot_nav_state._last_summary_time = now
                feedback_warnings = result.get("motion_feedback_warnings") or {}
                previous_warnings = ((previous or {}).get("latest_task_result") or {}).get(
                    "motion_feedback_warnings") or {}
                for axis, warning in feedback_warnings.items():
                    if warning != previous_warnings.get(axis):
                        logger.warning("速度反馈异常 task=%s point=%s attempt=%s：%s",
                                       result.get("task_id"), result.get("task_point_name"),
                                       result.get("attempt_id"), warning.get("summary"))
                departure = result.get("departure") or {}
                motion_failure = result.get("last_motion_failure") or {}
                logger.info(
                    "导航说明 task=%s point=%s attempt=%s：当前=%s；阶段=%s；%s；"
                    "恢复=%s %s；结果=%s；%s%s",
                    result.get("task_id"), result.get("task_point_name"),
                    result.get("attempt_id"), nav_state.get("state"),
                    (nav_state.get("navigation") or {}).get("phase"),
                    departure.get("summary") or "本次离桩结果尚无记录",
                    recovery.get("state"), recovery.get("reason") or "",
                    result.get("status"), result.get("failure_summary") or
                    ('此前动作异常：' + motion_failure['summary'] if motion_failure.get("summary")
                     else result.get("reason") or ""),
                    ('；' + charge_note) if charge_note else '')
                logger.info("📊 机器人状态摘要：%s", json.dumps(summary, ensure_ascii=False))
            return nav_state
        else:
            logger.error(f"❌ 机器人状态查询失败，状态码：{response.status_code}")
            return None
    except Exception as e:
        logger.error(f"❌ 机器人状态查询异常：{str(e)}")
        return None


def wait_robot_arrive(attempt_id, max_wait_time=600):
    started_at = time.time()
    terminal_states = {"SUCCEEDED", "FAILED", "CANCELED", "INTERRUPTED"}
    while time.time() - started_at <= max_wait_time:
        if current_task_event.is_set() or (return_home_requested.is_set() and max_wait_time == 600):
            try:
                requests.post(ROBOT_CANCEL_NAV_URL, json={'attempt_id': attempt_id}, timeout=10)
            except requests.RequestException as error:
                logger.warning('等待期间指定取消暂未确认: %s', error)
            return {'status': 'CANCELED' if current_task_event.is_set() else 'FAILED',
                    'reason_code': 'TASK_CANCELED' if current_task_event.is_set() else 'RETURN_HOME_REQUESTED'}
        nav_state = query_robot_nav_state(attempt_id)
        if nav_state is not None:
            result = nav_state.get("task_result") or {}
            if (result.get("attempt_id") == attempt_id and
                    result.get("status") in terminal_states):
                return result
        time.sleep(NAV_STATE_QUERY_INTERVAL)
    logger.error(f"等待导航终态超时 (attempt_id={attempt_id})")


    return None
# ===================== Java 任务转发 =====================
def report_pending_task_result(nav_state=None):
    nav_state = nav_state or query_robot_nav_state()
    pending = [record for record in ((nav_state or {}).get("pending_task_results") or [])
               if isinstance(record, dict)]
    if pending:
        result = next((
            record for record in pending
            if record.get("attempt_id") and record.get("status") != "RUNNING"
            and not record.get("acknowledged", True)), None)
        if result is None:
            return False
    else:
        result = (nav_state or {}).get("task_result") or {}
        if (not result.get("attempt_id") or result.get("status") == "RUNNING" or
                result.get("acknowledged", True)):
            return False

    if navigation_result_consumed(result.get('attempt_id')):
        return acknowledge_navigation_result(result['attempt_id'])

    status = navigation_cloud_status(result)
    partial_failure = result.get("partial_failure")
    if status is None:
        return False
    task_id = result.get("task_id")
    if task_id and not update_task_state(
            task_id, status,
            partial_failure if partial_failure and result.get("status") == "SUCCEEDED" else
            result if result.get("status") != "SUCCEEDED" else None,
            point=result):
        return False

    attempt_id = result.get("attempt_id")
    try:
        response = requests.post(ROBOT_ACK_TASK_RESULT_URL,
                                 json={"attempt_id": attempt_id}, timeout=10)
        return response.status_code == 200
    except Exception as error:
        logger.error(f"确认导航结果失败 (attempt_id={attempt_id}): {error}")
        return False


def retry_pending_task_results(continuous=False):
    attempts = 0
    while continuous or attempts < 24:
        if continuous and TASK_DISPATCH_LOCK.locked():
            time.sleep(5)
            continue
        send_pending_task_updates()
        if continuous:
            mission = dispatch_mission()
            if (mission and mission.get('phase') == 'WAITING_HOME' and
                    time.time() >= mission.get('retry_after', 0) and
                    TASK_DISPATCH_LOCK.acquire(blocking=False)):
                resume_interrupted_dispatch()
                continue
        nav_state = query_robot_nav_state()
        pending = (nav_state or {}).get("pending_task_results") or []
        result = pending[0] if pending else (nav_state or {}).get("task_result") or {}
        if not result or result.get("acknowledged", True):
            if not continuous:
                return
            time.sleep(15)
            continue
        if result.get("status") != "RUNNING" and report_pending_task_result(nav_state):
            attempts = 0
            if not continuous:
                return
            continue
        attempts += 1
        time.sleep(5)
    logger.warning("仍有机器人任务结果未能向服务端补报")


def send_robot_service_heartbeat():
    """向云端上报本服务仍在运行。robotId 取自 robot.json 的 robot_id。"""
    robot_id = get_robot_id()
    if not robot_id:
        logger.error("无法获取 robot_id，跳过服务心跳")
        return False
    try:
        response = requests.post(
            ROBOT_SERVICE_HEARTBEAT_URL,
            json={"robotId": robot_id},
            timeout=10)
        if cloud_response_success(response):
            logger.info("服务心跳已上报 robotId=%s", robot_id)
            return True
        logger.error("服务心跳失败，HTTP %s，响应: %s",
                     response.status_code, response.text[:500])
        return False
    except requests.RequestException as error:
        logger.error("服务心跳异常: %s", error)
        return False


def robot_service_heartbeat_worker():
    logger.info("服务心跳已启动，间隔 %s 秒", ROBOT_SERVICE_HEARTBEAT_INTERVAL)
    while True:
        try:
            send_robot_service_heartbeat()
        except Exception as error:
            logger.error("服务心跳线程异常: %s", error)
        time.sleep(ROBOT_SERVICE_HEARTBEAT_INTERVAL)


def send_client_task(client_data):
    try:
        java_response = requests.post(
            JAVA_TASK_URL,
            json=client_data,
            timeout=30
        )
        logger.info(f"✅ 数据转发至Java接口成功，响应状态码：{java_response.status_code}")
        java_response_data = java_response.json()
        logger.info(f"📥 Java接口返回数据：\n{json.dumps(java_response_data, ensure_ascii=False, indent=2)}")
        return java_response_data
    except requests.exceptions.Timeout:
        error_msg = "数据转发至Java接口超时（超过30秒）"
        logger.error(f"❌ {error_msg}")
        return {'success': False, 'message': 'Timeout', "code": 301}
    except Exception as e:
        error_msg = f"数据转发至Java接口失败或解析返回数据异常：{str(e)}"
        logger.error(f"❌ {error_msg}")
        return {'success': False, 'message': str(e), "code": 301}


# ===================== Flask 接口 =====================

@app.route('/convertPgmToPng', methods=['POST'])
def convert_pgm_to_png_endpoint():
    if not PGM_TARGET_DIR.exists():
        return jsonify({
            "code": -1,
            "msg": "Directory not found",
            "path": str(PGM_TARGET_DIR)
        }), 404

    if not PGM_TARGET_DIR.is_dir():
        return jsonify({
            "code": -1,
            "msg": "Path is not a directory",
            "path": str(PGM_TARGET_DIR)
        }), 400

    pgm_files = [
        f for f in PGM_TARGET_DIR.iterdir()
        if f.is_file() and f.suffix.lower() == '.pgm'
    ]

    if not pgm_files:
        return jsonify({
            "code": 0,
            "msg": "No .pgm files found.",
            "data": {
                "converted_files": [],
                "uploaded_jsons": [],
                "total": 0,
                "errors": []
            }
        })

    logger.info(f"Found {len(pgm_files)} .pgm files. Starting conversion...")

    robot_id = get_robot_id()
    if not robot_id:
        return jsonify({
            "code": -1,
            "msg": "robot_id not available. Check /home/user/robot.json",
            "data": None
        }), 500

    converted_files = []
    uploaded_jsons = []
    errors = []

    for pgm_file in pgm_files:
        try:
            png_name = convert_pgm_to_png(pgm_file)
            converted_files.append(png_name)
            logger.info(f"Converted: {pgm_file.name} → {png_name}")
        except Exception as e:
            error_msg = str(e)
            errors.append({"file": pgm_file.name, "error": error_msg})
            logger.error(f"Failed to convert {pgm_file.name}: {error_msg}")
            continue

        # 上传json
        json_file = pgm_file.with_suffix('.json')
        if not json_file.exists():
            logger.warning(f"No corresponding .json file found for {pgm_file.name}")
            continue

        if upload_map_info(json_file, robot_id):
            uploaded_jsons.append(json_file.name)
        else:
            errors.append({"file": json_file.name, "error": "Upload failed"})

        #上传pgm
        pgm_wj = pgm_file.with_suffix('.pgm')
        if not pgm_wj.exists():
            logger.warning(f"No corresponding .json file found for {pgm_wj.name}")
            continue

        if upload_map_info(pgm_wj, robot_id):
            uploaded_jsons.append(pgm_wj.name)
        else:
            errors.append({"file": pgm_wj.name, "error": "Upload failed"})

        #上传yaml
        yaml_wj = pgm_file.with_suffix('.yaml')
        if not yaml_wj.exists():
            logger.warning(f"No corresponding .json file found for {yaml_wj.name}")
            continue

        if upload_map_info(yaml_wj, robot_id):
            uploaded_jsons.append(yaml_wj.name)
        else:
            errors.append({"file": yaml_wj.name, "error": "Upload failed"})


    result = {
        "code": 200,
        "msg": "Conversion and upload completed",
        "data": {
            "total_files": len(pgm_files),
            "converted_count": len(converted_files),
            "converted_files": converted_files,
            "uploaded_jsons": uploaded_jsons,
            "errors": errors
        }
    }

    logger.info(
        f"Process finished: {len(converted_files)} converted, "
        f"{len(uploaded_jsons)} uploaded, {len(errors)} errors."
    )
    return jsonify(result)

@app.route('/<path:filename>')
def download_upgraded_file(filename):
    safe_filename = secure_filename(filename)
    if safe_filename != filename:
        logger.warning(f"⚠️ 拒绝不安全的文件名请求: {filename}")
        return jsonify({"code": -1, "msg": "Invalid filename"}), 400

    file_path = UPGRADED_DIR / filename
    if not file_path.is_file():
        logger.error(f"❌ 请求的文件不存在或不是普通文件: {file_path}")
        return jsonify({"code": -1, "msg": "File not found"}), 404

    try:
        return send_from_directory(UPGRADED_DIR, filename, as_attachment=True)
    except Exception as e:
        logger.error(f"❌ 发送文件失败 {filename}: {e}")
        return jsonify({"code": -1, "msg": "Internal error"}), 500


def download_upgrade_package(source_url, file_name):
    """下载完整升级包并原子替换，避免 MCU 读取未完成的文件。"""
    safe_name = secure_filename(file_name)
    if not safe_name or safe_name != file_name:
        raise ValueError("升级文件名不安全")
    if not isinstance(source_url, str) or not source_url.startswith(("http://", "https://")):
        raise ValueError("fileUrl 必须是 HTTP 或 HTTPS 地址")

    UPGRADED_DIR.mkdir(parents=True, exist_ok=True)
    target = UPGRADED_DIR / safe_name
    temp_path = UPGRADED_DIR / f".{safe_name}.{uuid.uuid4().hex}.part"
    size = 0
    try:
        with requests.get(source_url, stream=True, timeout=(10, 300)) as response:
            response.raise_for_status()
            with temp_path.open("xb") as output:
                for chunk in response.iter_content(chunk_size=64 * 1024):
                    if not chunk:
                        continue
                    size += len(chunk)
                    if size > MAX_UPGRADE_FILE_SIZE:
                        raise ValueError("升级包超过 64 MiB")
                    output.write(chunk)
                output.flush()
                os.fsync(output.fileno())
        if size == 0:
            raise ValueError("升级包为空")
        os.replace(temp_path, target)
        logger.info("STM32 升级包下载完成: %s (%s bytes)", target, size)
        return target
    except Exception:
        try:
            temp_path.unlink()
        except FileNotFoundError:
            pass
        raise


UPGRADE_TERMINAL_STATES = {"REJECTED", "TRANSFER_COMPLETED", "FAILED"}
STM32_UPGRADE_REQUEST_LOCK = threading.Lock()
upgrade_bridge = None


MCU_RESTART_TOPIC = "/mcu_restart"
MCU_RESTART_COMMAND = "restart_mcu"
MCU_RESTART_RETRY_SEC = 60


def next_mcu_restart_time(now):
    """返回 now 之后的下一个本地时间 00:10。"""
    scheduled = now.replace(hour=0, minute=10, second=0, microsecond=0)
    if now >= scheduled:
        scheduled += timedelta(days=1)
    return scheduled


def mcu_restart_blocked(nav_state):
    """不在充电时不重启 MCU。充电信号缺失同样推迟。"""
    if not isinstance(nav_state, dict):
        return True
    return nav_state.get("charge_signal_active") is not True


def mcu_daily_restart_worker():
    """每天本地时间 00:10 发一次 MCU 重启；当时未充电则每分钟再查。"""
    pending_date = None
    sent_date = None
    announced_at = None
    while True:
        try:
            now = datetime.now()
            if pending_date is None:
                target = next_mcu_restart_time(now)
                if announced_at != target:
                    logger.info("MCU 每日重启计划在 %s", target.isoformat(timespec="seconds"))
                    announced_at = target
                remaining = (target - now).total_seconds()
                if remaining > 30:
                    time.sleep(min(remaining - 5, 60))
                    continue
                if remaining > 0:
                    time.sleep(remaining)
                pending_date = target.date()
                continue
            if sent_date == pending_date:
                pending_date = None
                continue
            if upgrade_bridge is None:
                raise RuntimeError("MCU 重启 ROS 桥接未就绪")
            nav_state = query_robot_nav_state()
            if mcu_restart_blocked(nav_state):
                logger.warning(
                    "MCU 每日重启推迟到充电: charge_signal_active=%s",
                    None if not isinstance(nav_state, dict)
                    else nav_state.get("charge_signal_active"))
                time.sleep(MCU_RESTART_RETRY_SEC)
                continue
            upgrade_bridge.publish_mcu_restart()
            sent_date = pending_date
            pending_date = None
            durable_info("已发送每日 MCU 重启命令: %s", sent_date.isoformat())
        except Exception as error:
            logger.error("MCU 每日重启调度异常: %s", error)
            time.sleep(MCU_RESTART_RETRY_SEC)


class UpgradeBridge(Node):
    """常驻转发升级请求并缓存 robot_control_node 返回的最新状态。"""

    def __init__(self):
        super().__init__('task_service_upgrade_bridge')
        self.publisher = self.create_publisher(String, '/upgrade_request', 10)
        self.restart_publisher = self.create_publisher(String, MCU_RESTART_TOPIC, 10)
        self.subscription = self.create_subscription(
            String, '/upgrade_status', self.status_callback, 10)
        self._lock = threading.Lock()
        self._active_request_id = None
        self._latest_status = None

    def can_accept(self):
        with self._lock:
            return self._active_request_id is None

    def submit(self, payload):
        request_id = payload['requestId']
        with self._lock:
            if self._active_request_id is not None:
                raise RuntimeError(f"已有 MCU 升级正在进行: {self._active_request_id}")
            self._active_request_id = request_id
            self._latest_status = {
                "requestId": request_id,
                "file": payload['file'],
                "state": "REQUESTED",
                "step": "task service 已提交升级请求",
                "timestamp": datetime.now().isoformat(timespec="seconds"),
            }

        message = String()
        message.data = json.dumps(payload, ensure_ascii=False)
        try:
            self.publisher.publish(message)
        except Exception:
            with self._lock:
                self._active_request_id = None
                self._latest_status["state"] = "FAILED"
                self._latest_status["step"] = "发布 ROS 升级请求失败"
            raise
        logger.info("📤 已发布 MCU 升级请求: %s", message.data)
        return self.get_status(request_id)

    def publish_mcu_restart(self):
        deadline = time.monotonic() + 5.0
        while (self.restart_publisher.get_subscription_count() < 1
                and time.monotonic() < deadline):
            time.sleep(0.2)
        if self.restart_publisher.get_subscription_count() < 1:
            raise RuntimeError("mcu_restart 没有订阅者")
        message = String()
        message.data = MCU_RESTART_COMMAND
        durable_info(
            "即将发送每日 MCU 重启命令: %s",
            datetime.now().isoformat(timespec="seconds"))
        self.restart_publisher.publish(message)
        durable_info("已发布 MCU 重启命令到 %s", MCU_RESTART_TOPIC)

    def status_callback(self, message):
        try:
            status = json.loads(message.data)
            if not isinstance(status, dict):
                raise ValueError("升级状态不是 JSON 对象")
            with self._lock:
                request_id = status.get("requestId") or self._active_request_id
                if (self._active_request_id and request_id and
                        request_id != self._active_request_id):
                    logger.warning("忽略其他升级请求的状态: %s", request_id)
                    return
                status["requestId"] = request_id
                status["timestamp"] = datetime.now().isoformat(timespec="seconds")
                self._latest_status = status
                if status.get("state") in UPGRADE_TERMINAL_STATES:
                    self._active_request_id = None
            logger.info("📥 MCU 升级状态: %s", json.dumps(status, ensure_ascii=False))
        except Exception as error:
            logger.error("❌ 解析 MCU 升级状态失败: %s", error)

    def get_status(self, request_id=None):
        with self._lock:
            if self._latest_status is None:
                return None
            if request_id and self._latest_status.get("requestId") != request_id:
                return None
            return dict(self._latest_status)

@app.route("/exeRobotTask", methods=["POST"])
def exe_robot_task():
    try:
        client_data = request.get_json()
        if not client_data:
            return jsonify({"code": -1, "msg": "未接收到有效JSON数据"})

        logger.info(f"✅ 接收客户端任务:\n{json.dumps(client_data, ensure_ascii=False, indent=2)}")

        java_resp = send_client_task(client_data)

        if not isinstance(java_resp, dict):
            return jsonify({"code": -1, "msg": "Java 服务返回格式错误"})

        if java_resp.get("code") != 200 or not java_resp.get("success"):
            return jsonify({"code": -1, "msg": "Java 服务处理失败", "data": java_resp})

        task_info = java_resp.get("data", {})
        logger.info(f"✅ 接收服务端任务:\n{json.dumps(task_info, ensure_ascii=False, indent=2)}")

        if not task_info:
            return jsonify({"code": 0, "msg": "任务信息不存在!"})

        json_file_name = task_info.get("jsonFileName")
        if json_file_name:
            try:
                safe_update_robot_json({
                    "jsonFileName": json_file_name
                })
            except Exception as e:
                logger.error(f"❌ 写入 jsonFileName 失败: {e}")
                return jsonify({"code": -1, "msg": f"写入 jsonFileName 失败: {e}"})
        else:
            logger.warning("⚠️ Java 返回的任务数据中未包含 jsonFileName，回航功能可能受限")

        task_points = task_info.get("taskMxList", [])
        taskId = task_info.get("taskId", "")

        if not task_points:
            return jsonify({"code": 0, "msg": "无任务点需要执行"})

        threading.Thread(target=dispatch_robot_tasks, args=(task_points, taskId, task_info.get("intervalTime", 5)), daemon=True).start()

        return jsonify({
            "code": 0,
            "msg": "任务已接收并开始执行",
            "data": {"task_count": len(task_points)}
        })

    except Exception as e:
        error_msg = f"任务处理异常: {str(e)}"
        logger.error(f"❌ {error_msg}")
        return jsonify({"code": -1, "msg": error_msg})

@app.route("/stm32Upgrade", methods=["POST"])
def send_stm32_upgrade():
    try:
        client_data = request.get_json()
        if not client_data:
            return jsonify({"code": -1, "msg": "未接收到有效JSON数据"})

        logger.info(f"✅ 接收 STM32 升级请求:\n{json.dumps(client_data, ensure_ascii=False, indent=2)}")

        file_name = client_data.get("fileName")
        file_ver = client_data.get("fileVer")
        file_url = client_data.get("fileUrl")
        request_id = client_data.get("requestId") or f"mcu-{uuid.uuid4().hex}"

        if not file_name or not isinstance(file_name, str) or not file_name.strip():
            return jsonify({"code": -1, "msg": "缺少有效的 fileName"})
        if not file_ver or not isinstance(file_ver, str):
            return jsonify({"code": -1, "msg": "缺少有效的 fileVer"})
        if (not isinstance(request_id, str) or len(request_id) > 64 or
                not re.fullmatch(r"[A-Za-z0-9._:-]+", request_id)):
            return jsonify({"code": -1, "msg": "requestId 格式无效"})
        if not ROS2_AVAILABLE or upgrade_bridge is None:
            return jsonify({"code": -1, "msg": "MCU 升级 ROS 桥接服务未就绪"})

        safe_name = secure_filename(file_name)
        if not safe_name or safe_name != file_name:
            return jsonify({"code": -1, "msg": "fileName 不安全"})
        with STM32_UPGRADE_REQUEST_LOCK:
            if not upgrade_bridge.can_accept():
                return jsonify({"code": -1, "msg": "已有 MCU 升级正在进行",
                                "data": upgrade_bridge.get_status()})
            try:
                if file_url:
                    download_upgrade_package(file_url, safe_name)
                elif not (UPGRADED_DIR / safe_name).is_file():
                    return jsonify({"code": -1, "msg": "缺少 fileUrl，且本地升级包不存在"})
            except Exception as error:
                logger.error("❌ 下载 STM32 升级包失败: %s", error)
                return jsonify({"code": -1, "msg": f"升级包下载失败: {error}"})

            upgrade_request = {
                "requestId": request_id,
                "version": file_ver,
                "file": safe_name,
                "url": str(UPGRADED_DIR)
            }
            try:
                current_status = upgrade_bridge.submit(upgrade_request)
            except Exception as error:
                logger.error("❌ 发布 ROS2 升级请求失败: %s", error)
                return jsonify({"code": -1, "msg": f"ROS2 发布失败: {error}"})

        return jsonify({
            "code": 0,
            "msg": "升级请求已提交，可通过状态接口查询进度",
            "data": current_status
        })

    except Exception as e:
        error_msg = f"STM32 升级处理异常: {str(e)}"
        logger.error(f"❌ {error_msg}")
        return jsonify({"code": -1, "msg": error_msg})


@app.route("/stm32Upgrade/status", methods=["GET"])
def get_stm32_upgrade_status():
    if upgrade_bridge is None:
        return jsonify({"code": -1, "msg": "MCU 升级 ROS 桥接服务未就绪"})
    request_id = request.args.get("requestId")
    status = upgrade_bridge.get_status(request_id)
    if status is None:
        return jsonify({"code": -1, "msg": "未找到升级状态"}), 404
    return jsonify({"code": 0, "msg": "success", "data": status})

@app.route("/optAedDev", methods=["POST"])
def optAedDev():
    try:
        client_data = request.get_json()
        if not client_data:
            return jsonify({"code": -1, "msg": "未接收到有效JSON数据"})

        logger.info(f"✅ 接收 操作aed 机仓指令:\n{json.dumps(client_data, ensure_ascii=False, indent=2)}")

        # 提取指令（支持 cmd 或 data 字段，兼容不同传参方式）
        cmd = client_data.get("cmd")
        if not cmd or not isinstance(cmd, str):
            return jsonify({"code": -1, "msg": "指令有误，必须提供有效的 cmd 字段（如 open/close）"})

        # 验证指令合法性（仅允许 open/close，可根据需要扩展）
        valid_cmds = {"open", "close"}
        if cmd.lower() not in valid_cmds:
            return jsonify({
                "code": -1,
                "msg": f"不支持的指令，仅允许：{', '.join(valid_cmds)}"
            })
        cmd = cmd.lower()  # 统一转为小写

        # 构造与ROS2命令行完全一致的消息格式
        # 格式：{"data": "open"} 或 {"data": "close"}
        aed_payload = {
            'data': cmd
        }

        if ROS2_AVAILABLE:
            try:
                # 创建临时 publisher（轻量、一次性）
                node = rclpy.create_node('aed_cmd_temp')
                publisher = node.create_publisher(String, '/aed_cmd', 10)

                # 等待publisher建立连接
                time.sleep(1)

                msg = String()
                msg.data = cmd
                logger.info(f"---------------------------> {msg.data}")
                publisher.publish(msg)
                time.sleep(1)

                logger.info(f"📤 已发布AED请求到 /aed_cmd: {msg.data} (指令: {cmd})")

                # 清理资源
                node.destroy_node()
            except Exception as e:
                logger.error(f"❌ 发布 ROS2 AED请求失败: {e}")
                return jsonify({"code": -1, "msg": f"ROS2 发布失败: {str(e)}"})
        else:
            logger.warning("⚠️ ROS2 不可用，无法发布AED请求")
            return jsonify({"code": -1, "msg": "ROS2 未启用，无法发送AED请求"})

        return jsonify({
            "code": 0,
            "msg": f"AED请求已成功转发至 ROS2（指令：{cmd}）",
            "data": aed_payload
        })

    except Exception as e:
        error_msg = f"AED 处理异常: {str(e)}"
        logger.error(f"❌ {error_msg}")
        return jsonify({"code": -1, "msg": error_msg})

@app.route("/cancel_navigation", methods=["POST"])
def cancel_navigation():
    global current_task_event

    # 先阻止后续下发，再请求底层取消；即使 HTTP 超时也不能继续新点位。
    current_task_event.set()
    return_home_requested.clear()
    mission = None
    try:
        mission = dispatch_mission()
        dispatch_mission(clear=True)
    except Exception:
        logger.exception('取消时检查点清理失败，继续请求底层停车')
    try:
        resp = requests.post(ROBOT_CANCEL_NAV_URL, json={}, timeout=10)
        confirmed = resp.status_code == 200 and resp.json().get('status') == 'success'
    except (requests.RequestException, ValueError) as error:
        logger.error('底层取消暂未确认: %s', error)
        confirmed = False
    if mission and mission.get('task_id'):
        update_task_state(mission['task_id'], TASK_STATUS_DELETED, {
            'reason_code': 'TASK_CANCELED', 'reason': 'Task canceled by the operator.'})
    return jsonify({'code': 0, 'msg': '后续任务已取消，底层停车已确认' if confirmed else
                    '后续任务已取消，底层停车尚待确认'})


# ===================== ROS2 Battery Monitor =====================

JSON_FILE_PATH = "/home/user/robot.json"
BATTERY_KEYS = {"status", "percentage", "voltage", "battery", "update_time", "charge_status"}


class BatteryMonitor(Node):
    def __init__(self):
        super().__init__('battery_monitor_node')
        self.json_path = JSON_FILE_PATH
        self.last_percentage = -1.0
        self.latest_battery = None
        self.battery_log_timer = self.create_timer(20 * 60, self.log_battery_status)

        self.subscriber = self.create_subscription(
            BatteryState,
            "/battery_state",
            self.battery_callback,
            10
        )
        logger.info("🔋 ROS2 电池监控节点已启动，订阅 /battery_state 话题")

    def _now_str(self):
        from datetime import datetime
        return datetime.now().strftime("%Y-%m-%d %H:%M:%S")

    def _load_json_safely(self):
        try:
            robot_data = safe_read_robot_json()
            return robot_data
        except (json.JSONDecodeError, PermissionError, OSError) as e:
            logger.error(f"读取 {self.json_path} 失败: {e}")
            return {}

    def _save_battery_only(self, battery_data):
        safe_update_robot_json(battery_data)

    def log_battery_status(self):
        if self.latest_battery is None:
            logger.warning("🔋 电池状态：尚未收到 /battery_state 数据")
            return
        battery = self.latest_battery
        charge_value = GlobalConfig.global_charge_state
        charge_status = {0: "正在充电", 1: "未充电"}.get(charge_value, "未知")
        logger.info(
            "🔋 电池状态：SOC=%s%%，电压=%sV，电流=%sA，充电状态=%s（value=%s），采样时间=%s",
            battery["percentage"], battery["voltage"], battery["battery"],
            charge_status, charge_value, battery["update_time"],
        )

    def battery_callback(self, msg):
        try:
          #  logger.info(f"电量信息: {msg}")
            percentage = round(msg.percentage, 0) if msg.percentage is not None else 0
            voltage = round(msg.voltage, 2) if msg.voltage is not None else 0
            current = round(msg.current, 2) if msg.current is not None else 0

            # 2. 【核心逻辑】读取 robot.json 获取上一次的电量
            time.sleep(1)  # 暂停 1 秒
            last_voltage = None

            try:
                robot_data = safe_read_robot_json()
                last_voltage = float(robot_data.get("voltage")) if "voltage" in robot_data else None
            except Exception as e:
                logger.warning(f"⚠️ 读取历史电量失败，将视为首次运行: {e}")

            # 3. 仅记录电压变化；充电状态由 /alarm_state 提供
            if last_voltage is not None:
                if voltage > last_voltage:
                    logger.info(f"⚡ 电池电压上升: {last_voltage:.2f}V -> {voltage:.2f}V，SOC={percentage:.0f}%")
                elif voltage < last_voltage:
                    logger.debug(f"🔋 电池电压下降: {last_voltage:.2f}V -> {voltage:.2f}V，SOC={percentage:.0f}%")
                else:
                    pass

                 #   logger.info(f"ℹ️ charge_status 默认为不变")

            # 更新 JSON 中的基础电池数据
            battery_data = {
                "status": "已连接",
                "percentage": str(percentage),
                "voltage": str(voltage),
                "battery": str(current),
                "update_time": self._now_str(),
            }
            first_sample = self.latest_battery is None
            self.latest_battery = battery_data
            if first_sample:
                self.log_battery_status()
            self._save_battery_only(battery_data)

            # logger.info(f"⚠️ 当前电量 ({percentage}%)！")

            # 获取当前全局充电状态
            current_charge_value = GlobalConfig.global_charge_state
            # logger.info(f"⚠️ 当前充电状态为 ({current_charge_value})！")

            # ===================== 核心区域开始 =====================

            # 1. 超时检测逻辑 (放在最前面，独立于低电量判断，优先检查)
            current_time = time.time()
            time_since_last_return = current_time - GlobalConfig.last_return_home_timestamp

            # 如果超过 180 (3分钟) 且 仍然没有进入充电状态(0)，并且确实已经发起过返航
            if time_since_last_return > 180 and current_charge_value != 0 and GlobalConfig.last_return_home_timestamp != 0:
                logger.warning(
                    f"⚠️ 返航超时检测：已过去 {int(time_since_last_return)} 秒，仍未充电，重置计数器准备重试！")
                GlobalConfig.LOW_BATTERY_COUNT = 0  # 重置计数，为下一次触发做准备
                GlobalConfig.last_return_home_timestamp = 0  # 重置时间戳

            # 2. 低电量判断与计数
            if percentage < 10 and current_charge_value != 0 and percentage > 0:
                GlobalConfig.LOW_BATTERY_COUNT += 1

                # 3. 触发返航 (只在计数器刚好变成 1 时执行)
                if GlobalConfig.LOW_BATTERY_COUNT == 1:
                    logger.warning(f"⚠️ 电量低于10% ({percentage}%)，首次尝试回航充电！")

                    json_file_name = None
                    if ROBOT_JSON_PATH.exists():
                        try:
                            robot_data = safe_read_robot_json()
                            json_file_name = robot_data.get("jsonFileName")
                        except Exception as e:
                            logger.error(f"读取 robot.json 失败: {e}")

                    if json_file_name:
                        # ✅ 记录返航发起的时间戳，用于后续的超时检测
                        GlobalConfig.last_return_home_timestamp = current_time
                        if TASK_DISPATCH_LOCK.locked():
                            return_home_requested.set()
                            return
                        threading.Thread(
                            target=go_home_for_charging,
                            args=(json_file_name,),
                            daemon=True
                        ).start()
                    else:
                        logger.error("❌ robot.json 中无 jsonFileName，无法回航")
            # ===================== 核心区域结束 =====================

        except Exception as e:
            logger.error(f"解析电池消息失败: {e}")
            fallback = {
                "status": "解析错误",
                "percentage": "0",
                "voltage": "0",
                "battery": "0",
                "update_time": self._now_str()
            }
            self._save_battery_only(fallback)

# 尿床监控
# ===================== ROS2 Bed Wetting Info Subscriber =====================
class BedWettingSubscriber(Node):
    def __init__(self):
        super().__init__('bed_wetting_subscriber')
        self.subscription = self.create_subscription(
            String,
            '/bed_wetting_info',
            self.listener_callback,
            10
        )
        logger.info("🛏️ 已订阅 /bed_wetting_info 话题")

    def listener_callback(self, msg):
        try:
            payload = msg.data.strip()
            logger.info(f"🔌 收到尿床的数据: {payload}")
            if not payload:
                logger.warning("⚠️ 收到空的 bed_wetting_info 消息")
                return

            data = json.loads(payload)
            robot_id = get_robot_id()
            if not robot_id:
                logger.error("❌ 无法获取 robot_id，跳过上传尿湿数据")
                return

            data["robotId"] = robot_id

            # 异步上传（避免阻塞 ROS2 回调线程）
            threading.Thread(target=self._upload_bed_wet_data, args=(data,), daemon=True).start()

        except json.JSONDecodeError as e:
            logger.error(f"❌ 接收到的 bed_wetting_info 不是合法 JSON: {payload}, error: {e}")
        except Exception as e:
            logger.error(f"❌ 处理 bed_wetting_info 消息异常: {e}")

    def _upload_bed_wet_data(self, data):
        try:
            response = requests.post(BED_WETTING_URL, json=data, timeout=15)
            if response.status_code == 200:
                logger.info(f"✅ 尿湿数据上传成功: {data}")
            else:
                logger.error(f"❌ 尿湿数据上传失败 (status={response.status_code}): {response.text}")
        except Exception as e:
            logger.error(f"❌ 尿湿数据上传异常: {e}")

def start_ros2_bet_wet_monitor():
    if not ROS2_AVAILABLE:
        logger.warning("跳过启动 ROS2 尿床监控（依赖缺失）")
        return

    try:
        monitor = BedWettingSubscriber()
        logger.info("🔋 ROS2 尿床线程已启动")
        rclpy.spin(monitor)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        logger.error(f"ROS2 尿床线程已退出: {e}")
    finally:
        monitor.destroy_node()

# ---------------------电池----------------------------------
def start_ros2_battery_monitor():
    if not ROS2_AVAILABLE:
        logger.warning("跳过启动 ROS2 电池监控（依赖缺失）")
        return

    try:
        monitor = BatteryMonitor()
        logger.info("🔋 ROS2 电池监控线程已启动")
        rclpy.spin(monitor)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        logger.error(f"ROS2 电池监控线程异常退出: {e}")
    finally:
        monitor.destroy_node()

# ===================== MQTT 客户端 =====================

def on_mqtt_connect(client, userdata, flags, rc):
    if rc == 0:
        robot_id = get_robot_id()
        if robot_id:
            topic = f"{robot_id}_task"
            client.subscribe(topic, qos=MQTT_SUBSCRIBE_QOS)
            logger.info(f"MQTT 连接成功，订阅主题: {topic} qos={MQTT_SUBSCRIBE_QOS}")

            voice_topic = f"{robot_id}_voice"
            client.subscribe(voice_topic, qos=MQTT_SUBSCRIBE_QOS)
            logger.info(f"MQTT 连接成功，订阅语音主题: {voice_topic} qos={MQTT_SUBSCRIBE_QOS}")

            # 新增：订阅日志上传主题
            log_topic = f"{robot_id}_log"
            client.subscribe(log_topic, qos=MQTT_SUBSCRIBE_QOS)
            logger.info(f"MQTT 连接成功，订阅日志上传主题: {log_topic} qos={MQTT_SUBSCRIBE_QOS}")

        else:
            logger.error("❌ 无法获取 robot_id，MQTT 无法订阅任务主题")
    else:
        logger.error(f"❌ MQTT 连接失败，返回码: {rc}")

def on_mqtt_message(client, userdata, msg):
    """
    MQTT 消息回调函数
    """
    try:
        payload = msg.payload.decode('utf-8')
        logger.info(f"📥 收到 MQTT 任务消息: {payload}")

        # 语音消息单独处理，不经过任务队列
        if msg.topic.endswith("_voice"):
            try:
                data = json.loads(payload)
                voice_url = data.get("voice")
                if voice_url:
                    threading.Thread(target=play_audio_from_url, args=(voice_url,), daemon=True).start()
                else:
                    logger.warning("⚠️ 语音消息中未找到 'voice' 字段")
            except json.JSONDecodeError:
                logger.error("❌ 语音消息 JSON 解析失败")
            return  # 语音消息处理完就返回，不入队

        # 新增：日志上传主题单独处理
        if msg.topic.endswith("_log"):
            try:
                data = json.loads(payload)
                # 上传当天服务日志及扩展日志，保留本地文件。
                logger.info("📤 收到日志上传指令，上传当天服务日志及扩展日志")
                threading.Thread(target=upload_today_log, daemon=True).start()
                return  # 日志上传指令处理完就返回，不入队
            except json.JSONDecodeError:
                logger.error("❌ 日志上传指令 JSON 解析失败")
                return

        # 非语音消息才放入任务队列
        mqtt_task_queue.put(payload)

    except Exception as e:
        logger.error(f"❌ MQTT 消息入队异常: {e}")

# 同步当天服务日志及扩展日志
def upload_today_log():
    """上传当天服务日志及不限日期的扩展日志，保留本地文件。"""
    try:
        if not LOG_DIR.is_dir():
            logger.info("日志目录不存在，跳过上传: %s", LOG_DIR)
            return False
        robot_id = get_robot_id()
        if not robot_id:
            logger.error("无法获取 robot_id，跳过日志上传")
            return False
        today_name = f"tauri_ros_service_{time.strftime('%Y%m%d')}.log"
        prefixes = ("log_laser_", "log_nav_", "log_planner_", "log_server_",
                    "log_wheel_ekf_", "xiaoxin_", "power_")
        log_files = sorted(
            path for path in LOG_DIR.iterdir()
            if not path.is_symlink() and path.is_file() and path.suffix == ".log"
            and (path.name == today_name or path.name.startswith(prefixes)))
        success_count = 0
        fail_count = 0
        for log_file in log_files:
            try:
                if log_file.stat().st_size == 0:
                    logger.info("跳过空日志: %s", log_file.name)
                    continue
                with log_file.open("rb") as stream:
                    response = requests.post(
                        LOG_UPLOAD_URL,
                        files={"files": (log_file.name, stream, "text/plain")},
                        data={"robotId": robot_id}, timeout=300)
                if response.status_code == 200:
                    result = response.json()
                    if (isinstance(result, dict) and result.get("success") is not False
                            and (str(result.get("code")) == "200" or
                                 (result.get("code") is None and result.get("success") is True))):
                        success_count += 1
                        logger.info("日志上传成功（本地保留）: %s", log_file.name)
                        continue
                fail_count += 1
                logger.error("日志上传失败: %s，HTTP %s，响应: %s",
                             log_file.name, response.status_code, response.text[:500])
            except Exception as error:
                fail_count += 1
                logger.error("上传日志 %s 异常: %s", log_file.name, error)
        logger.info("日志上传完成：成功 %s 个，失败 %s 个", success_count, fail_count)
        return success_count > 0 and fail_count == 0
    except Exception as error:
        logger.error("收集上传日志异常: %s", error)
        return False

def mqtt_task_dispatcher():
    """
    后台调度线程：负责从队列中取出消息并分发执行。
    """
    logger.info("mqtt 的定时任务开始启用!")
    while True:
        try:
            payload = mqtt_task_queue.get()
            task_data = json.loads(payload)

            # --- 消息分拣逻辑 ---
            task_points = task_data.get("taskMxList", [])
            json_file_name = task_data.get("jsonFileName")  # 提取 jsonFileName

            # 情况 A：包含导航点，执行导航任务
            if task_points:
                logger.info(f"🚀 从队列取出新导航任务，启动独立线程执行...")
                threading.Thread(target=dispatch_robot_tasks,
                                 args=(task_points, task_data.get("taskId", ''), task_data.get("intervalTime", 5)),
                                 daemon=True).start()

            # --- 新增：情况 C：包含 jsonFileName，更新本地配置 ---
            elif json_file_name:
                safe_update_robot_json({"jsonFileName": json_file_name})
                logger.info(f"💾 (MQTT) 成功写入 jsonFileName: {json_file_name}")

            # 情况 D：无法识别的任务
            else:
                logger.warning(f"⚠️ 收到无法识别的 MQTT 任务: {payload}")

        except Exception as e:
            logger.error(f"❌ 任务调度执行异常: {e}")
        finally:
            mqtt_task_queue.task_done()

def start_mqtt_client_with_reconnect():
    def run_mqtt():
        while True:
            robot_id = get_robot_id()
            if not robot_id:
                logger.warning("⚠️ 无 robot_id，跳过本次 MQTT 连接尝试")
                time.sleep(10)
                continue

            client = mqtt.Client(client_id=MQTT_CLIENT_ID)
            client.username_pw_set(MQTT_USER, MQTT_PASSWORD)
            client.on_connect = on_mqtt_connect
            client.on_message = on_mqtt_message

            try:
                logger.info(f"📡 尝试连接 MQTT 服务器 {MQTT_BROKER}:{MQTT_PORT} ...")
                client.connect(MQTT_BROKER, MQTT_PORT, keepalive=60)
                logger.info("✅ MQTT 连接成功，进入消息循环")
                client.loop_forever()
            except Exception as e:
                logger.error(f"❌ MQTT 连接失败: {e}，10 秒后重试...")
                client.disconnect()
                time.sleep(10)
            finally:
                client.disconnect()

    mqtt_thread = threading.Thread(target=run_mqtt, daemon=True)
    mqtt_thread.start()
    return mqtt_thread

# ===================== 主程序 =====================
ros_battery_thread = None
mqtt_thread = None
ros_image_subscriber = None
ros_bed_wetting_subscriber = None
upgrade_bridge_executor = None
upgrade_bridge_thread = None

def signal_handler(sig, frame):
    """收到退出信号时，清理所有资源"""
    logger.info("🛑 收到中断信号，正在关闭服务...")

    # 停止图像订阅器
    global ros_image_subscriber
    if ros_image_subscriber:
        ros_image_subscriber.stop()

    # 🔊 销毁全局 pygame.mixer
    quit_global_mixer()

    # 关闭 ROS2
    if ROS2_AVAILABLE:
        rclpy.shutdown()

    logger.info("🛑 服务已关闭")
    sys.exit(0)

# ===================== 轮询读取头部状态 =====================
def poll_head_state(max_attempts=10, interval_sec=60):
    logger.info(f"⏳ 开始轮询 /head_state（最多 {max_attempts} 次，间隔 {interval_sec}s）...")
    for attempt in range(1, max_attempts + 1):
        logger.info(f"📡 第 {attempt} 次尝试读取 /head_state...")
        reader = HeadStateSubscriber()
        if reader.subscribe_once():
            logger.info("✅ 成功获取头部状态，轮询结束。")
            return
        if attempt < max_attempts:
            logger.info(f"⚠️ 第 {attempt} 次失败，{interval_sec} 秒后重试...")
            time.sleep(interval_sec)
    logger.warning("❌ 轮询失败，使用默认行程值 (0, 0)")

# ===================== 日志上传函数 =====================
def upload_yesterday_log():
    """
    扫描日志文件夹内的所有日志文件（排除今天的），逐个上传到服务器
    日志文件名格式：tauri_ros_service_YYYYMMDD.log
    """
    try:
        # 获取今天的日期字符串，用于排除今天的日志
        today_str = time.strftime("%Y%m%d", time.localtime(time.time()))

        logger.info(f"-----------log---------->{today_str}")

        # 检查日志目录是否存在
        if not LOG_DIR.exists():
            logger.info(f"ℹ️ 日志目录不存在，跳过上传: {LOG_DIR}")
            return False

        # 扫描目录下所有 .log 文件
        log_files = list(LOG_DIR.glob("tauri_ros_service_*.log"))

        if not log_files:
            logger.info(f"ℹ️ 日志目录中没有找到日志文件: {LOG_DIR}")
            return False

        # 过滤掉今天的日志文件
        log_files_to_upload = [
            f for f in log_files
            if today_str not in f.name
        ]

        if not log_files_to_upload:
            logger.info(f"ℹ️ 没有需要上传的历史日志文件（今天的日志不处理）")
            return False

        # 获取 robot_id
        robot_id = get_robot_id()
        if not robot_id:
            logger.error("❌ 无法获取 robot_id，跳过日志上传")
            return False

        logger.info(f"📤 发现 {len(log_files_to_upload)} 个历史日志文件需要上传")

        upload_success_count = 0
        upload_fail_count = 0

        # 逐个上传日志文件
        for log_file in log_files_to_upload:
            try:
                # 检查文件是否为空
                if log_file.stat().st_size == 0:
                    logger.warning(f"⚠️ 日志文件为空，跳过上传并删除: {log_file}")
                    try:
                        log_file.unlink()
                        logger.info(f"🗑️ 已删除空日志文件: {log_file.name}")
                    except Exception as e:
                        logger.warning(f"⚠️ 删除空日志文件失败: {e}")
                    continue

                logger.info(f"📤 开始上传日志文件: {log_file.name} (大小: {log_file.stat().st_size} 字节)")

                # 上传日志文件
                with open(log_file, "rb") as f:
                    files = {"files": (log_file.name, f, "text/plain")}
                    data = {"robotId": robot_id}
                    response = requests.post(LOG_UPLOAD_URL, files=files, data=data, timeout=300)

                if response.status_code == 200:
                    result = response.json()
                    if result.get("code") == 200 or result.get("success"):
                        logger.info(f"✅ 日志上传成功: {log_file.name}")
                        # 上传成功后删除日志文件
                        try:
                            log_file.unlink()
                            logger.info(f"🗑️ 已删除本地日志文件: {log_file.name}")
                        except Exception as e:
                            logger.warning(f"⚠️ 删除日志文件失败: {e}")
                        upload_success_count += 1
                    else:
                        logger.error(f"❌ 日志上传失败: {log_file.name}, 响应: {result}")
                        upload_fail_count += 1
                else:
                    logger.error(
                        f"❌ 日志上传失败: {log_file.name}, 状态码: {response.status_code}, 响应: {response.text}")
                    upload_fail_count += 1

            except Exception as e:
                logger.error(f"❌ 上传日志文件 {log_file.name} 异常: {e}")
                upload_fail_count += 1

        # 汇总上传结果
        logger.info(f"📊 日志上传完成：成功 {upload_success_count} 个，失败 {upload_fail_count} 个")

        # 如果全部上传成功返回 True，否则返回 False
        return upload_fail_count == 0 and upload_success_count > 0

    except Exception as e:
        logger.error(f"❌ 上传历史日志异常: {e}")
        return False


#发送 {"cmd": "upload_log"} → 上传今天的日志
if __name__ == "__main__":
    restore_dispatch = dispatch_mission() is not None
    if restore_dispatch:
        TASK_DISPATCH_LOCK.acquire()

    if not ROBOT_JSON_PATH.exists():
        logger.critical("❌ robot.json 不存在，服务拒绝启动")
        sys.exit(1)

    time.sleep(30)

    # 上传前一天的日志
    log_upload_thread = threading.Thread(target=upload_yesterday_log,daemon=True,name="log-upload-thread")
    log_upload_thread.start()
    logger.info("🚀 日志上传线程已启动")

    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)

    # ✅ 全局只初始化一次 rclpy
    if ROS2_AVAILABLE:
        rclpy.init()
        logger.info("✅ rclpy 已全局初始化（仅一次）")

        try:
            upgrade_bridge = UpgradeBridge()
            upgrade_bridge_executor = rclpy.executors.SingleThreadedExecutor()
            upgrade_bridge_executor.add_node(upgrade_bridge)
            upgrade_bridge_thread = threading.Thread(
                target=upgrade_bridge_executor.spin,
                daemon=True,
                name="mcu-upgrade-bridge")
            upgrade_bridge_thread.start()
            logger.info("✅ MCU 升级 ROS 桥接服务已启动")
            threading.Thread(
                target=mcu_daily_restart_worker,
                daemon=True,
                name="mcu-daily-restart").start()
            logger.info("MCU 每日 00:10 重启调度已启动")
        except Exception as error:
            upgrade_bridge = None
            logger.error("❌ MCU 升级 ROS 桥接服务启动失败: %s", error)


        # --- 新增：延迟并轮询读取头部状态 ---
        def delayed_poll():
            time.sleep(30)
            poll_head_state(max_attempts=10, interval_sec=60)

        poll_thread = threading.Thread(target=delayed_poll, daemon=True)
        poll_thread.start()
        logger.info("🚀 已启动头部状态轮询线程")

    # ========== 🔊 全局初始化 pygame.mixer（仅一次） ==========
    init_global_mixer()

    # 启动按设备本地时间切换的音量策略。
    start_volume_policy_monitor()

    # 启动电池监控
    ros_battery_monitor = None
    ros_battery_executor = None

    if ROS2_AVAILABLE:
        try:
            ros_battery_monitor = BatteryMonitor()
            ros_battery_executor = rclpy.executors.SingleThreadedExecutor()
            ros_battery_executor.add_node(ros_battery_monitor)
            ros_battery_thread = threading.Thread(
                target=ros_battery_executor.spin,
                daemon=True
            )
            ros_battery_thread.start()
            logger.info("🔋 ROS2 电池监控已启动（独立 executor）")
            time.sleep(5)
        except Exception as e:
            logger.error(f"❌ 启动电池监控失败: {e}")

    # 启动持久化图像订阅器
    if ROS2_AVAILABLE:
        ros_image_subscriber = ImageSubscriber()
        ros_image_subscriber.start()
        time.sleep(3)
    else:
        logger.info("📸 ROS2 图像订阅器未启用（ROS2 不可用）")

    # 启动尿湿信息订阅器
    if ROS2_AVAILABLE:
        try:
            ros_bed_wetting_subscriber = BedWettingSubscriber()
            bed_wetting_executor = rclpy.executors.SingleThreadedExecutor()
            bed_wetting_executor.add_node(ros_bed_wetting_subscriber)
            bed_wetting_thread = threading.Thread(
                target=bed_wetting_executor.spin,
                daemon=True
            )
            bed_wetting_thread.start()
            logger.info("🛏️ ROS2 尿湿信息订阅器已启动（独立 executor）")
            time.sleep(5)
        except Exception as e:
            logger.error(f"❌ 启动尿湿订阅器失败: {e}")

    # 启动 Alarm State 订阅器
    if ROS2_AVAILABLE:
        try:
            alarm_state_subscriber = AlarmStateSubscriber()
            alarm_state_executor = rclpy.executors.SingleThreadedExecutor()
            alarm_state_executor.add_node(alarm_state_subscriber)
            alarm_state_thread = threading.Thread(
                target=alarm_state_executor.spin,
                daemon=True
            )
            alarm_state_thread.start()
            logger.info("🚨 ROS2 Alarm State 订阅器已启动（独立 executor）")
            time.sleep(5)
        except Exception as e:
            logger.error(f"❌ 启动 Alarm State 订阅器失败: {e}")

    logger.info("⏳ 等待 ROS 2 网络发现机制建立连接 (5 秒)...")
    time.sleep(5)

    if restore_dispatch:
        threading.Thread(target=resume_interrupted_dispatch, daemon=True).start()

    heartbeat_thread = threading.Thread(
        target=robot_service_heartbeat_worker, daemon=True, name="robot-service-heartbeat")
    heartbeat_thread.start()

    # 启动 MQTT
    mqtt_thread = start_mqtt_client_with_reconnect()

    # 创建一个后台线程来运行任务调度器，使其与主程序并行工作
    mqtt_dispatcher_thread = threading.Thread(target=mqtt_task_dispatcher, daemon=True)
    mqtt_dispatcher_thread.start()
    result_recovery_thread = threading.Thread(
        target=retry_pending_task_results, kwargs={"continuous": True}, daemon=True)
    result_recovery_thread.start()

    logger.info("=" * 50)
    logger.info("🚀 机器人 + PGM 转换 + 地图上传 + 电池监控 + MQTT 任务 服务启动成功！")
    logger.info(f"📡 服务地址：http://{SERVER_HOST}:{SERVER_PORT}")
    logger.info(f"🔗 机器人接口：POST /exeRobotTask")
    logger.info(f"🔗 PGM 转换 & 上传接口：GET /convertPgmToPng")
    logger.info(f"📁 PGM 目录：{PGM_TARGET_DIR}")
    logger.info(f"🤖 robot.json 路径：{ROBOT_JSON_PATH}")
    if ROS2_AVAILABLE:
        logger.info("🔋 电池监控：已启用（监听 /battery_state），仅更新电池字段")
        logger.info("📸 图像订阅：已启用（持久化订阅压缩图像）")
    else:
        logger.info("⚠️ 电池监控和图像订阅：未启用（ROS2 不可用）")
    logger.info(f"🔊 音频播放：pygame.mixer 全局模式（已初始化，不销毁）")
    logger.info("=" * 50)

    try:
        app.run(host=SERVER_HOST, port=SERVER_PORT, debug=False, use_reloader=False)
    finally:
        if ros_image_subscriber:
            ros_image_subscriber.stop()
        # 🔊 确保退出时销毁全局 mixer
        quit_global_mixer()
        if ROS2_AVAILABLE:
            rclpy.shutdown()

        logger.info("🛑 服务已关闭")
