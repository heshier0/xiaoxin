# MapEditor — 通过 HTTP + rosbridge 连接机器人（ROS2 / PC 共用）
import math
import sys
import yaml
import json
from datetime import datetime
import time
import numpy as np
from PIL import Image
import os

from concurrent.futures import ThreadPoolExecutor
from threading import Thread

from PyQt5.QtWidgets import (QApplication, QMainWindow, QLabel, QVBoxLayout, QHBoxLayout,
                             QWidget, QSlider, QSpinBox, QColorDialog, QPushButton, QFileDialog,
                             QListWidget, QSplitter, QToolBar, QStatusBar, QMessageBox, QLineEdit,
                             QScrollArea, QComboBox, QGroupBox, QFormLayout, QGridLayout, QFrame,
                             QInputDialog, QListWidgetItem)

from PyQt5.QtGui import QPixmap, QImage, QPainter, QColor, QPen, QBrush, QWheelEvent
from PyQt5.QtCore import Qt, QPoint, pyqtSignal, QRectF, QPointF, QTimer, pyqtSlot

from map_edit.map_label import MapLabel
from map_edit.point_with_tag import PointWithTag
from map_edit import config as map_config
from map_edit import __version__ as MAP_EDIT_VERSION

import requests
import roslibpy

_LOCALIZATION_ERROR_MESSAGES = {
    'manual_relocalization_required': '需要手动重定位',
    'localization_switching': '定位配置正在切换',
    'startup_localization_pending': '启动定位正在验证',
    'tf_unavailable': '定位坐标变换尚不可用',
    'tf_stale': '定位坐标变换已过期',
    'pose_invalid': '定位位姿无效',
    'pose_out_of_bounds': '定位位姿超出地图范围',
    'pose_jump': '定位位姿发生异常跳变',
    'relocalization_no_match': '重定位未找到匹配',
    'relocalization_safety_gate': '匹配修正量超出安全阈值',
    'relocalization_pending': '重定位正在验证',
    'localization_not_ready': '定位尚未就绪',
    'localization_not_trusted': '定位不可信，已拒绝导航',
}
_LOCALIZATION_ERROR_CODES = frozenset(_LOCALIZATION_ERROR_MESSAGES)


def _localization_snapshot(payload):
    """Normalize localization fields from /nav_state or a navigation error."""
    payload = payload if isinstance(payload, dict) else {}
    localization = payload.get('localization')
    localization = localization if isinstance(localization, dict) else {}
    relocalization = (
        payload.get('relocalization') or localization.get('relocalization'))
    relocalization = relocalization if isinstance(relocalization, dict) else {}
    ready = localization.get('navigation_ready') is True
    reason = (
        payload.get('reason') or localization.get('reason') or
        relocalization.get('reason') or '')
    code = payload.get('error_code') or localization.get('error_code')

    if ready:
        code = None
    elif not code:
        reason_key = str(reason).lower()
        mode = str(localization.get('mode') or '').lower()
        if 'manual_relocalization_required' in reason_key:
            code = 'manual_relocalization_required'
        elif 'safety_gate' in reason_key:
            code = 'relocalization_safety_gate'
        elif 'no_match' in reason_key:
            code = 'relocalization_no_match'
        elif localization.get('switching') or mode.startswith('switching'):
            code = 'localization_switching'
        elif mode == 'manual_initial_pose_pending':
            code = 'relocalization_pending'
        elif any(token in mode for token in ('startup', 'initializing')):
            code = 'startup_localization_pending'
        else:
            code = 'localization_not_ready'

    return {
        'navigation_ready': ready,
        'error_code': code,
        'message': (
            payload.get('message') or localization.get('message') or
            ('定位已就绪' if ready else _LOCALIZATION_ERROR_MESSAGES.get(
                code, '定位尚未就绪'))
        ),
        'reason': reason,
        'localization': localization,
        'relocalization': relocalization,
    }


def _format_localization_details(payload):
    """Build a user-facing Chinese explanation for localization failures."""
    snapshot = _localization_snapshot(payload)
    code = snapshot.get('error_code') or 'localization_not_ready'
    summary = _LOCALIZATION_ERROR_MESSAGES.get(
        code, snapshot.get('message') or '定位尚未就绪')
    lines = [
        summary,
        f'错误代码：{code}',
    ]
    if snapshot.get('message') and snapshot['message'] != summary:
        lines.append(f"服务端信息：{snapshot['message']}")
    if snapshot.get('reason'):
        lines.append(f"原因：{snapshot['reason']}")

    localization = snapshot['localization']
    location_bits = []
    if localization.get('mode'):
        location_bits.append(f"模式={localization['mode']}")
    if localization.get('config'):
        location_bits.append(f"配置={localization['config']}")
    if 'pose_trusted' in localization:
        location_bits.append(
            f"位姿可信={'是' if localization['pose_trusted'] else '否'}")
    if location_bits:
        lines.append('定位状态：' + '；'.join(location_bits))

    relocalization = snapshot['relocalization']

    def metric(key):
        value = relocalization.get(key)
        if (
            isinstance(value, (int, float)) and not isinstance(value, bool) and
            math.isfinite(float(value))
        ):
            return float(value)
        return None

    if 'score' in relocalization or 'origin_score' in relocalization:
        score = metric('score')
        origin_score = metric('origin_score')
        lines.append(
            f"匹配分数={'--' if score is None else f'{score:.3f}'}；"
            f"原位置分数={'--' if origin_score is None else f'{origin_score:.3f}'}")

    if 'correction_distance' in relocalization:
        distance = metric('correction_distance')
        lines.append(
            f"修正距离：{'--' if distance is None else f'{distance:.3f} m'}")
    if 'correction_yaw' in relocalization:
        yaw = metric('correction_yaw')
        lines.append(
            '修正角度：--' if yaw is None else
            f'修正角度：{yaw:.3f} rad（{math.degrees(yaw):.2f}°）')

    def flag_text(value):
        return '是' if value is True else '否' if value is False else '未知'

    result_bits = []
    if 'matched' in relocalization:
        result_bits.append(
            f"匹配成功={flag_text(relocalization['matched'])}")
    if 'accepted' in relocalization:
        result_bits.append(
            f"已接受={flag_text(relocalization['accepted'])}")
    if result_bits:
        lines.append('匹配结果：' + '；'.join(result_bits))
    return '\n'.join(lines)


def _localization_status_text(payload):
    snapshot = _localization_snapshot(payload)
    if snapshot['navigation_ready']:
        return '定位已就绪'
    code = snapshot.get('error_code') or 'localization_not_ready'
    message = _LOCALIZATION_ERROR_MESSAGES.get(
        code, snapshot.get('message') or '定位尚未就绪')
    return f"定位未就绪：{message} [{code}]"


def _is_localization_failure(payload):
    return (
        isinstance(payload, dict) and (
            payload.get('error') == 'Robot localization is not ready' or
            payload.get('error_code') in _LOCALIZATION_ERROR_CODES
        )
    )


# --- roslibpy 补丁：究极解决 "fragment" 处理器缺失及消息重组问题 ---
try:
    import json
    import roslibpy
    import roslibpy.comm.comm
    
    # 原始初始化方法
    original_proto_init = roslibpy.comm.comm.RosBridgeProtocol.__init__
    
    def patched_proto_init(self, *args, **kwargs):
        original_proto_init(self, *args, **kwargs)
        
        # 为每个连接实例创建独立的片段缓冲区
        self._fragment_buffers = {}

        def fragment_handler(message):
            msg_id = message.get('id')
            num = message.get('num')
            total = message.get('total')
            data = message.get('data')
            
            if not msg_id:
                return

            if msg_id not in self._fragment_buffers:
                self._fragment_buffers[msg_id] = [None] * total
            
            # print(f"[DEBUG] Fragment received: id={msg_id}, num={num}/{total}")
            
            # 填入片段 (num 是从 0 开始的)
            if num < total:
                self._fragment_buffers[msg_id][num] = data
            
            # 检查是否凑齐
            if all(f is not None for f in self._fragment_buffers[msg_id]):
                # print(f"[DEBUG] Reassembly complete for id={msg_id}. Total parts: {len(self._fragment_buffers[msg_id])}")
                full_json_str = "".join(self._fragment_buffers[msg_id])
                del self._fragment_buffers[msg_id]
                
                # print(f"[DEBUG] Reassembled Message Preview: {full_json_str[:200]}")

                # 将重组后的数据重新投递给 on_message 处理器
                # 注意：某些版本的 roslibpy 在 on_message 中会尝试对输入进行 decode()
                # 因此我们将其转换为 bytes 投递
                try:
                    # Parse explicitly to check content before sending
                    # parsed = json.loads(full_json_str) 
                    # print(f"[DEBUG] Parsed topic: {parsed.get('topic')}, op: {parsed.get('op')}")
                    
                    self.on_message(full_json_str.encode('utf-8'))
                    # print("[DEBUG] Reassembled message dispatched to on_message")
                except Exception as ex:
                    print(f"DEBUG: Error processing reassembled message: {ex}")
        
        # 注入处理器
        self._message_handlers['fragment'] = fragment_handler
        
    roslibpy.comm.comm.RosBridgeProtocol.__init__ = patched_proto_init
    print("DEBUG: Global monkeypatch applied to RosBridgeProtocol (Reassembly enabled)")
except Exception as e:
    print(f"DEBUG: Failed to apply roslibpy reassembly monkeypatch: {e}")
# --------------------------------------------------------

class MapEditor(QMainWindow):
    # 定义线程安全的信号
    signal_status_message = pyqtSignal(str)
    signal_nav_status = pyqtSignal(str)
    signal_refresh_list = pyqtSignal()
    signal_show_warning = pyqtSignal(str, str)  # (title, message)
    signal_show_critical = pyqtSignal(str, str)  # (title, message)
    signal_show_info = pyqtSignal(str, str)  # (title, message)
    signal_depth_status = pyqtSignal(str, str, str)  # (text, style, tooltip)
    signal_poll_result = pyqtSignal(str, object)
    signal_mapping_ui = pyqtSignal(str, bool, str)  # (state, active, message)
    
    def __init__(self, ip=None):
        super().__init__()
        pc_mode = map_config.is_pc_mode()
        title_suffix = " PC 版" if pc_mode else ""
        self.setWindowTitle(f"地图编辑器{title_suffix}（V{MAP_EDIT_VERSION}）")
        self.setGeometry(0, 0, 1000, 700)

        # PC: python -m map_edit_pc [机器人IP]  或 export MAP_EDIT_ROBOT_IP=<IP>
        # ROS2: ros2 run map_edit map_edit_node -- <机器人IP>
        self.default_ip = ip if ip else map_config.default_robot_ip()
        self.rosbridge_port = map_config.rosbridge_port()
        self.map_topic_name = "/map"
        self.api_port = str(map_config.api_port())

        # 初始化变量
        self.map_image = None
        self.map_resolution = 0.05
        self.map_origin = [0.0, 0.0, 0.0]
        self.points = []  # 存储 PointWithTag 对象
        self.current_tag = "tag"
        self.tag_prefix = "tag"  # tag前缀
        self.tag_counter = 0  # tag计数器
        self.is_mapping_active = False
        self._mapping_request_in_progress = False
        self.map_pixmap = None
        self.file_name = map_config.default_map_stem()
        self.base_dir = map_config.map_dir()
        os.makedirs(self.base_dir, exist_ok=True)
        if not self.base_dir.endswith(os.sep):
            self.base_dir += os.sep
        print(f"[map_edit] 启动 v{MAP_EDIT_VERSION}，地图目录: {self.base_dir}")
        self.point_path = None # 点位文件
        self.selected_point_index = None  # 记录当前选中的点索引
        
        # 默认配置已移动到初始化变量之前

        # 机器人位姿相关
        self.robot_pose = None  # 存储机器人位姿 (x, y, theta)
        
        # 激光雷达安装位姿 (laser_link -> base_link)
        # 默认：Lidar安装在中心 (0,0,0)。如果你的雷达在前侧，比如偏移 0.2m，则设置 x=0.2
        self.laser_offset_x = 0.29374
        self.laser_offset_y = -0.003
        self.laser_offset_yaw = 0.0
        self.laser_flip_y = True
        self.is_setting_pose = False
        # Door capture/semantic-door annotation intentionally removed (rollback).

    
        # 重要：必须先创建UI，再启动定时器或连接ROS，防止回调访问未初始化的UI组件
        self.create_ui()
        
        # 连接线程安全的信号到槽函数
        self.signal_status_message.connect(self._on_status_message)
        self.signal_nav_status.connect(self._on_nav_status)
        self.signal_refresh_list.connect(self.refresh_points_list)
        self.signal_show_warning.connect(self._on_show_warning)
        self.signal_show_critical.connect(self._on_show_critical)
        self.signal_show_info.connect(self._on_show_info)
        self.signal_depth_status.connect(self._on_depth_status)
        self.signal_poll_result.connect(self._on_poll_result)
        self.signal_mapping_ui.connect(self._on_mapping_ui)
        self._poll_executor = ThreadPoolExecutor(
            max_workers=3, thread_name_prefix="map-edit-http")
        self._poll_futures = {}

        # 新增：定时器用于轮询导航状态
        self.status_timer = QTimer()
        self.status_timer.timeout.connect(self.poll_navigation_state)
        self.status_timer.start(1000)  # 1000ms = 1s

        # 新增：定时器用于轮询系统日志 (穿透监控)
        # self.log_timer = QTimer()
        # self.log_timer.timeout.connect(self.update_logs)
        # self.log_timer.start(2000)  # 2秒更新一次日志
        
        # Throttling timers
        self.last_odom_time = 0
        self.last_map_time = 0
        self.last_scan_time = 0
        
        # 定时重绘计时器，统一控制 UI 刷新率
        self.render_timer = QTimer()
        self.render_timer.timeout.connect(self.map_label.update)
        self.render_timer.start(50)  # 20fps

        self.api_base_url = f"http://{self.default_ip}:{self.api_port}"
        # 导航状态缓存：轮询失败时保持上次成功结果，避免误报「无法连接服务器」
        self._localization_status = _localization_snapshot({
            'error_code': 'startup_localization_pending',
            'message': '正在等待机器人定位状态',
            'reason': '尚未收到 /nav_state',
            'localization': {'navigation_ready': False},
        })
        self._localization_ready = False
        self._nav_status_cache = (
            _localization_status_text(self._localization_status),
            "color: #f0ad4e;",
        )
        self._apply_nav_status(*self._nav_status_cache)
        self.statusBar().showMessage(
            _localization_status_text(self._localization_status))
        self._nav_api_timeout = 2.0
        self._depth_status_cache = ("Depth: --", "color: #64748b;")
        self._depth_popup_suppress_until = 0.0
        self._last_depth_popup_error = None

        # 定时轮询机器人位置（通过 HTTP /current_pose），不依赖 rosbridge 话题订阅
        # 5Hz，保证位置显示流畅且不依赖 Cartographer 启动时序
        self.pose_poll_timer = QTimer()
        self.pose_poll_timer.timeout.connect(self._poll_robot_pose)
        self.pose_poll_timer.start(200)

        # Pull the latest scan snapshot over HTTP. Unlike a websocket stream,
        # polling cannot replay an old backlog behind a large /map message.
        self.scan_poll_timer = QTimer()
        self.scan_poll_timer.timeout.connect(self._poll_laser_scan)
        self.scan_poll_timer.start(200)

        # ROS Bridge Client
        self.ros_client = None
        self.map_listener = None
        self.odom_listener = None
        self.laser_listener = None
        
        # Cmd_vel publisher
        self.cmd_vel_talker = None
        self.move_timer = QTimer()
        self.move_timer.timeout.connect(self._on_move_timer)
        self.current_move_cmd = (0.0, 0.0) # (linear_x, angular_z)

        # 先从磁盘加载默认地图（不依赖 /map 是否在播）；有 ROS 后再由 map_callback 覆盖
        self._try_load_default_map_from_disk()

        # 自动连接（使用默认Ip）
        self.connect_to_ros(self.default_ip)

        # 首次打开自动弹出帮助
        QTimer.singleShot(500, self.show_help)

    def _try_load_default_map_from_disk(self):
        """从 map_dir 加载 .yaml/.pgm 作为底图。

        界面栅格优先来自 rosbridge 的 /map；若定位未启动，仍可从本地目录显示底图。
        """
        base = self.base_dir.rstrip(os.sep)
        yaml_path = os.path.join(base, f'{self.file_name}.yaml')
        if not os.path.isfile(yaml_path):
            try:
                yamls = sorted(
                    f for f in os.listdir(base)
                    if f.endswith('.yaml') and not f.startswith('.')
                )
                hint = f' maps 目录下现有: {yamls}' if yamls else f' maps 目录为空: {base}'
            except OSError as e:
                hint = f' 无法列出 maps 目录 {base}: {e}'
            print(
                f'[map_edit] 未找到默认地图 {yaml_path}；'
                f'请设置 MAP_EDIT_DEFAULT_MAP / ROBOT_DEFAULT_MAP_STEM 或菜单「切换地图」。{hint}',
            )
            return
        try:
            with open(yaml_path, 'r', encoding='utf-8') as f:
                cfg = yaml.safe_load(f)
            if not cfg:
                return
            image_name = cfg.get('image')
            if not image_name:
                print(f'[map_edit] {yaml_path} 缺少 image 字段')
                return
            resolution = float(cfg.get('resolution', 0.05))
            origin = cfg.get('origin', [0.0, 0.0, 0.0])
            negate = int(cfg.get('negate', 0))
            yaml_dir = os.path.dirname(os.path.abspath(yaml_path))
            pgm_path = os.path.join(yaml_dir, image_name)
            if not os.path.isfile(pgm_path):
                pgm_path = os.path.join(base, image_name)
            if not os.path.isfile(pgm_path):
                print(f'[map_edit] 找不到栅格文件: {image_name}（相对 {yaml_dir} 或 {base}）')
                return

            im = Image.open(pgm_path).convert('L')
            w, h = im.size
            pixels = im.tobytes()

            def byte_to_occ(b: int) -> int:
                if negate:
                    b = 255 - b
                if 198 <= b <= 212:
                    return -1
                if b >= 248:
                    return 0
                if b <= 7:
                    return 100
                return int(max(1, min(99, round((255.0 - b) * 100.0 / 255.0))))

            # OccupancyGrid: 行 y=0 为地图底边；PGM 首行多为图像顶行
            data = []
            for y_ros in range(h):
                y_pil = h - 1 - y_ros
                row_off = y_pil * w
                for x in range(w):
                    data.append(byte_to_occ(pixels[row_off + x]))

            ox = float(origin[0]) if len(origin) > 0 else 0.0
            oy = float(origin[1]) if len(origin) > 1 else 0.0
            oz = float(origin[2]) if len(origin) > 2 else 0.0
            map_info = {
                'resolution': resolution,
                'width': w,
                'height': h,
                'origin': {'position': {'x': ox, 'y': oy, 'z': oz}},
            }
            self.current_map_data = data
            self.current_map_info = map_info
            self.update_OccupancyGrid(data, map_info)
            if hasattr(self, 'statusBar'):
                self.statusBar().showMessage(f'已从磁盘加载地图: {yaml_path}')
            print(f'[map_edit] 已从磁盘加载 {yaml_path} + {pgm_path}')
        except Exception as e:
            print(f'[map_edit] 从磁盘加载地图失败: {e}')

    def reconnect_robot(self):
        """根据输入框 IP 重新连接机器人 HTTP 与 rosbridge。"""
        ip = self.ip_edit.text().strip()
        if not ip:
            QMessageBox.warning(self, "提示", "请输入机器人 IP 地址")
            return
        self.default_ip = ip
        self.api_base_url = f"http://{ip}:{self.api_port}"
        self._mark_localization_pending(
            'startup_localization_pending',
            '正在等待新机器人的定位状态',
            '机器人连接已切换',
        )
        self.connect_to_ros(ip)
        self.statusBar().showMessage(f"正在连接机器人 {ip} …")

    def connect_to_ros(self, ip_address):
        """连接到 ROS Bridge（websocket，无需本地 ROS2）"""
        if self.ros_client:
            try:
                self.ros_client.terminate()
            except:
                pass
            self.ros_client = None

        try:
            print(f"Connecting to Rosbridge at {ip_address}:{self.rosbridge_port}...")
            self.ros_client = roslibpy.Ros(host=ip_address, port=self.rosbridge_port)
            self.ros_client.on_ready(self.on_ros_ready)
            
            # 解决 roslibpy 不支持 fragment 操作导致的崩溃问题
            # 注册一个空的 fragment 处理函数，至少保证不报错
            def dummy_handler(msg): pass
            self.ros_client.on('fragment', dummy_handler)
            if hasattr(self.ros_client, 'handlers'):
                self.ros_client.handlers['fragment'] = dummy_handler
                
            # 使用非阻塞方式运行
            self.ros_thread = Thread(target=self._run_ros_thread, daemon=True)
            self.ros_thread.start()
            
            # 更新API地址
            self.api_base_url = f"http://{ip_address}:{self.api_port}"
            self.statusBar().showMessage(f"正在连接 ROS Bridge: {ip_address}:{self.rosbridge_port}")
            
        except Exception as e:
             QMessageBox.critical(self, "连接失败", f"无法连接到 Rosbridge: {e}")

    def _run_ros_thread(self):
        """在线程中运行ROS循环，屏蔽信号处理以避免Twisted在非主线程报错"""
        import signal
        try:
            # 临时屏蔽信号注册和 wakeup_fd 设置
            # twisted reactor默认会注册信号，但在非主线程会报错
            original_signal = signal.signal
            original_wakeup = getattr(signal, 'set_wakeup_fd', None)
            
            signal.signal = lambda *args: None
            if original_wakeup:
                signal.set_wakeup_fd = lambda *args: -1
            
            self.ros_client.run_forever()
        except Exception as e:
            print(f"ROS Thread Error: {e}")
        finally:
             # 恢复（虽然在线程里恢复可能没用，因为reactor已经在运行了）
             # 如果reactor启动成功，它已经注册了（空的）handler
             pass

    def on_ros_ready(self):
        print("Connected to ROS bridge")

        # Global debug handler to see EVERYTHING coming in
        def debug_all_messages(msg):
            # Filter out some noise if needed, but for now want to see if /map exists
            if msg.get('topic') == '/map':
                print(f"[DEBUG-GLOBAL] Received RAW /map message. Op: {msg.get('op')}")
            elif msg.get('topic') == self.map_topic_name:
                 # print(f"[DEBUG-GLOBAL] Received {self.map_topic_name}")
                 pass
        
        self.ros_client.on('publish', debug_all_messages)
        
        # 订阅地图话题
        if self.map_listener: self.map_listener.unsubscribe()
        
        # 使用 roslibpy.Topic 订阅，并设置服务端限频 (1Hz) 和 覆盖队列
        self.map_listener = roslibpy.Topic(self.ros_client, self.map_topic_name, 'nav_msgs/OccupancyGrid', 
                                          throttle_rate=1000, 
                                          queue_length=1)
        self.map_listener.subscribe(self.map_callback)

        # 机器人位置通过 HTTP 轮询获取（见 _start_pose_poll），不依赖 rosbridge 话题
        
        # Publisher for cmd_vel
        if self.cmd_vel_talker: self.cmd_vel_talker.unadvertise()
        self.cmd_vel_talker = roslibpy.Topic(self.ros_client, '/cmd_vel', 'geometry_msgs/Twist')
        self.cmd_vel_talker.advertise()


    def switch_map_topic(self, topic_name):
        """切换地图订阅话题"""
        if self.map_topic_name == topic_name:
            return
            
        print(f"[DEBUG] Request to switch map topic to: {topic_name}")
        if self.map_topic_name == topic_name:
            print(f"[DEBUG] Already on topic {topic_name}, ignoring.")
            return
            
        print(f"[DEBUG] Switching topic from {self.map_topic_name} to {topic_name}")
        old_topic_name = self.map_topic_name # Save old topic name for clean unsubscription
        self.map_topic_name = topic_name
        self.last_map_time = 0 # Force update on switch
        
        # 更新按钮样式
        active_style = "background-color: #2563eb; color: white;"
        normal_style = "background-color: #ffffff; color: #333;"
        
        if hasattr(self, 'btn_map'):
            self.btn_map.setStyleSheet(active_style if topic_name == "/map" else normal_style)
            self.btn_costmap.setStyleSheet(active_style if topic_name == "/global_costmap/costmap" else normal_style)

        if self.ros_client and self.ros_client.is_connected:
            # 取消旧订阅并建立新订阅
            if self.map_listener:
                print(f"[DEBUG] Unsubscribing from old listener: {old_topic_name}")
                self.map_listener.unsubscribe()
                self.map_listener = None
                
                # 强力补丁：手动发送 unsubscribe 消息以确保服务端停止发送
                unsub_msg = roslibpy.Message({
                    'op': 'unsubscribe',
                    'topic': old_topic_name 
                })
                self.ros_client.send_on_ready(unsub_msg)
            
            # Clear fragment buffers to prevent ID collision with old stream
            if hasattr(self, '_fragment_buffers'):
                print(f"[DEBUG] Clearing fragment buffers. Keys before: {list(self._fragment_buffers.keys())}")
                self._fragment_buffers.clear()

            print(f"[DEBUG] Waiting 1.0s before subscribing to {self.map_topic_name} to clear traffic...")
            # Use QTimer to delay subscription
            QTimer.singleShot(1000, self._complete_switch_topic)

    def _complete_switch_topic(self):
            """Delayed subscription to the new topic"""
            if not self.ros_client or not self.ros_client.is_connected:
                print("[DEBUG] ROS client disconnected during switch delay")
                return

            print(f"[DEBUG] Creating new listener for {self.map_topic_name}")
            self.map_listener = roslibpy.Topic(self.ros_client, self.map_topic_name, 'nav_msgs/OccupancyGrid', 
                                              throttle_rate=1000, 
                                              queue_length=1)
            self.map_listener.subscribe(self.map_callback)
            
            # Critical: Confirm subscription sent
            print(f"[DEBUG] Sent subscribe request for {self.map_topic_name}")
            
            # 补丁：手动发送带 fragment_size 的订阅请求，支持大图传输
            msg = roslibpy.Message({
                'op': 'subscribe',
                'topic': self.map_topic_name,
                'type': 'nav_msgs/OccupancyGrid',
                'fragment_size': 100000000,
                'throttle_rate': 1000,
                'queue_length': 1
            })
            self.ros_client.send_on_ready(msg)
            self.statusBar().showMessage(f"已切换地图话题为: {self.map_topic_name}")

    # --- 抽象出的 HTTP 请求工具方法 ---
    def call_api(self, endpoint, method='POST', data=None, timeout=None):
        url = f"{self.api_base_url}{endpoint}"
        if timeout is None:
            timeout = 30 if method == 'POST' else 2.0
        try:
            if method == 'POST':
                response = requests.post(url, json=data, timeout=timeout)
            else:
                response = requests.get(url, timeout=timeout)
            return response.json()
        except Exception:
            return None
    
    # --- 线程安全的槽函数 ---
    @pyqtSlot(str)
    def _on_status_message(self, msg):
        """线程安全：更新状态栏消息"""
        self.statusBar().showMessage(msg)
    
    @pyqtSlot(str)
    def _on_nav_status(self, msg):
        """线程安全：更新导航状态标签"""
        self.nav_status_label.setText(msg)
    
    @pyqtSlot(str, str)
    def _on_show_warning(self, title, message):
        """线程安全：显示警告对话框"""
        QMessageBox.warning(self, title, message)
    
    @pyqtSlot(str, str)
    def _on_show_critical(self, title, message):
        """线程安全：显示错误对话框"""
        QMessageBox.critical(self, title, message)
    
    @pyqtSlot(str, str)
    def _on_show_info(self, title, message):
        """线程安全：显示信息对话框"""
        QMessageBox.information(self, title, message)

    @pyqtSlot(str, bool, str)
    def _on_mapping_ui(self, state, active, message):
        self._mapping_request_in_progress = False
        self.is_mapping_active = bool(active)
        if hasattr(self, 'btn_mapping'):
            self.btn_mapping.setEnabled(not active)
            self.btn_mapping.setText('建图模式' if not active else '建图中')
        if message:
            self.statusBar().showMessage(message)
        if state == 'MAPPING':
            QMessageBox.information(self, 'info', '已进入建图模式')
        elif state == 'ERROR':
            QMessageBox.critical(self, '建图启动失败', message or '请检查服务端日志')


    def _submit_poll(self, name, fetch):
        """Run one HTTP poll off the UI thread, without building a backlog."""
        future = self._poll_futures.get(name)
        if future is not None and not future.done():
            return
        future = self._poll_executor.submit(fetch)
        self._poll_futures[name] = future

        def publish_result(done):
            try:
                result = done.result()
            except Exception:
                result = None
            try:
                self.signal_poll_result.emit(name, result)
            except RuntimeError:
                pass

        future.add_done_callback(publish_result)

    @pyqtSlot(str, object)
    def _on_poll_result(self, name, result):
        if result is None:
            return
        if name == 'pose':
            self._apply_robot_pose(result)
        elif name == 'scan':
            self._apply_laser_scan(result)
        elif name == 'status':
            depth, nav_state = result
            if depth is not None:
                self._apply_depth_status(*depth)
            if nav_state is not None:
                self._apply_navigation_state(nav_state)
        elif name == 'localization_failure':
            self._apply_localization_state(result)

    def _poll_robot_pose(self):
        """Schedule the latest robot pose fetch without blocking Qt."""
        self._submit_poll('pose', self._fetch_robot_pose)

    def _fetch_robot_pose(self):
        try:
            resp = requests.get(
                f"http://{self.default_ip}:{self.api_port}/current_pose",
                timeout=0.4
            )
            if resp.status_code != 200:
                return None
            return resp.json()
        except Exception:
            return None

    def _apply_robot_pose(self, data):
        pose = data.get('pose') or {}
        if not pose:
            self.robot_pose = None
            self.map_label.update_robot_pose(None)
            if hasattr(self, 'coord_label'):
                self.coord_label.setText(data.get('reason') or "未重定位")
            return
        x = float(pose.get('x', 0.0))
        y = float(pose.get('y', 0.0))
        theta = float(pose.get('theta', 0.0))
        if not all(math.isfinite(v) for v in (x, y, theta)):
            return
        self.robot_pose = [x, y, theta]
        if hasattr(self, 'coord_label'):
            self.coord_label.setText(f"{x:.2f}, {y:.2f}, {theta:.2f}")
        self.map_label.update_robot_pose(self.robot_pose)

    def _poll_laser_scan(self):
        self._submit_poll('scan', self._fetch_laser_scan)

    def _fetch_laser_scan(self):
        try:
            resp = requests.get(
                f"http://{self.default_ip}:{self.api_port}/current_scan",
                timeout=0.4,
            )
            if resp.status_code != 200:
                return None
            return resp.json()
        except Exception:
            return None

    def _apply_laser_scan(self, scan):
        if float(scan.get('age', float('inf'))) > 1.0:
            self.map_label.update_laser_scan([])
            return
        self.laser_scan_callback(scan)

    def odom_callback(self, msg):
        current_time = time.time()
        if current_time - self.last_odom_time < 0.1:
            return
        self.last_odom_time = current_time

        try:
            # /tracked_pose 是 geometry_msgs/PoseStamped，结构为 msg['pose']
            pose = msg['pose']
            position = pose['position']
            orientation = pose['orientation']

            x, y, z, w = orientation['x'], orientation['y'], orientation['z'], orientation['w']
            siny_cosp = 2 * (w * z + x * y)
            cosy_cosp = 1 - 2 * (y * y + z * z)
            yaw = math.atan2(siny_cosp, cosy_cosp)

            self.robot_pose = [position['x'], position['y'], yaw]

            if hasattr(self, 'coord_label'):
                self.coord_label.setText(f"{position['x']:.2f}, {position['y']:.2f}, {yaw:.2f}")

            self.map_label.update_robot_pose(self.robot_pose)
        except Exception as e:
            print(f"Pose callback error: {e}")

    def map_callback(self, msg):
        """地图数据回调函数"""
        print(f"[DEBUG] map_callback triggered. Header: {msg.get('header')}")
        
        current_time = time.time()
        # Throttling to 2Hz (0.5s interval)
        if current_time - self.last_map_time < 0.5:
            # print(f"[DEBUG] Map update throttled. Diff: {current_time - self.last_map_time:.3f}s")
            return
        
        print(f"[DEBUG] Processing map update. Info: {msg.get('info')}")
        self.last_map_time = current_time
        
        # print("map_call")
        try:
            # roslibpy 返回字典
            map_data = msg['data'] 
            map_info = msg['info']
            
            # 更新地图数据
            self.current_map_data = map_data
            self.current_map_info = map_info
            
            self.update_OccupancyGrid(map_data, map_info)
        except Exception as e:
            print(f"Map callback error: {e}")

    def laser_scan_callback(self, msg):
        """激光雷达数据回调：将局部坐标转换为全局地图坐标"""
        current_time = time.time()
        # 提高数据处理频率到 10Hz，但不再触发重绘
        if current_time - self.last_scan_time < 0.1:
            return
        self.last_scan_time = current_time

        if not self.robot_pose:
            return
            
        try:
            angle_min = msg['angle_min']
            angle_increment = msg['angle_increment']
            
            # --- 优化点：点云降采样 (3倍) + NumPy 矢量化 ---
            # 直接对输入数据进行切片，显著减少后续 list comprehension 和 np.array 的循环次数
            raw_ranges = msg['ranges'][::3]
            
            robot_x, robot_y, robot_theta = self.robot_pose
            
            # Calculate laser position relative to robot
            cos_theta = math.cos(robot_theta)
            sin_theta = math.sin(robot_theta)
            
            laser_x = robot_x + (cos_theta * self.laser_offset_x - sin_theta * self.laser_offset_y)
            laser_y = robot_y + (sin_theta * self.laser_offset_x + cos_theta * self.laser_offset_y)

            # Vectorized processing with NumPy
            # 对于降采样后的数据进行处理
            ranges_clean = [r if r is not None else np.nan for r in raw_ranges]
            ranges = np.array(ranges_clean, dtype=np.float32)
            
            # Create angle array
            angles = angle_min + np.arange(len(ranges)) * (angle_increment * 3)
            
            # Filter valid points
            valid_mask = (ranges > 0.01) & (ranges < 50.0) & np.isfinite(ranges)
            
            if np.any(valid_mask):
                valid_ranges = ranges[valid_mask]
                valid_angles = angles[valid_mask]
                
                # Transform to global coordinates
                if self.laser_flip_y:
                    valid_angles = -valid_angles
                global_angles = valid_angles + robot_theta + self.laser_offset_yaw
                global_xs = laser_x + valid_ranges * np.cos(global_angles)
                global_ys = laser_y + valid_ranges * np.sin(global_angles)
                
                # Stack into (N, 2) array
                scan_points = np.column_stack((global_xs, global_ys)).tolist()
            else:
                scan_points = []

            self.map_label.update_laser_scan(scan_points)
            # self.map_label.update() # 被定时器取代
            
        except Exception as e:
            print(f"Laser scan error: {e}")

    
    def create_ui(self):
        # 设置全局样式表 (极致大字号，文字填满按钮)
        self.setStyleSheet("""
            QMainWindow { background-color: #f5f6f7; }
            QWidget { background-color: #f5f6f7; color: #333; font-family: 'Microsoft YaHei', sans-serif; font-size: 16px; }
            QGroupBox { 
                border: 2px solid #d1d5db; 
                border-radius: 8px; 
                margin-top: 12px; 
                padding-top: 15px;
                font-weight: bold;
                color: #2563eb;
                font-size: 18px;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 3px; }
            QPushButton { 
                background-color: #ffffff; 
                border: 2px solid #cbd5e1; 
                border-radius: 6px; 
                padding: 6px; 
                min-height: 40px; 
                font-size: 18px;
                font-weight: bold;
            }
            QPushButton:pressed { background-color: #eff6ff; }
            QLineEdit { 
                background-color: #ffffff; 
                border: 2px solid #cbd5e1; 
                border-radius: 6px; 
                padding: 6px; 
                font-size: 16px;
            }
            QListWidget { 
                background-color: #ffffff; 
                border: 2px solid #cbd5e1; 
                border-radius: 6px;
                font-size: 16px;
            }
            QListWidget::item {
                padding: 6px;
                border-bottom: 1px solid #f1f5f9;
            }
            QListWidget::item:selected {
                background-color: #eff6ff;
                color: #2563eb;
            }
            QStatusBar { background-color: #f1f5f9; color: #475569; font-size: 14px; }
        """)

        # 中央部件和主布局
        central_widget = QWidget()
        self.setCentralWidget(central_widget)
        main_layout = QHBoxLayout(central_widget)
        main_layout.setContentsMargins(4, 4, 4, 4)
        main_layout.setSpacing(4)
        
        # 左侧控制面板 (包装在 QScrollArea 中)
        scroll_area = QScrollArea()
        scroll_area.setWidgetResizable(True)
        scroll_area.setFrameShape(QFrame.NoFrame)
        scroll_area.setMinimumWidth(300)
        scroll_area.setMaximumWidth(600)

        control_panel = QWidget()
        control_layout = QVBoxLayout(control_panel)
        control_layout.setContentsMargins(8, 8, 8, 8)
        control_layout.setSpacing(8)
        scroll_area.setWidget(control_panel)

        # --- 机器人连接 ---
        conn_group = QGroupBox("机器人连接")
        conn_layout = QHBoxLayout()
        conn_layout.setSpacing(6)
        self.ip_edit = QLineEdit(self.default_ip)
        self.ip_edit.setPlaceholderText("机器人 IP，如 192.168.42.1")
        btn_reconnect = QPushButton("连接")
        btn_reconnect.clicked.connect(self.reconnect_robot)
        conn_layout.addWidget(QLabel("IP:"))
        conn_layout.addWidget(self.ip_edit, 1)
        conn_layout.addWidget(btn_reconnect)
        conn_group.setLayout(conn_layout)
        control_layout.addWidget(conn_group)

        # --- 地图话题 (独立分组) ---
        topic_group = QGroupBox("地图话题")
        topic_layout = QHBoxLayout()
        topic_layout.setSpacing(6)

        self.btn_map = QPushButton("Map")
        self.btn_map.clicked.connect(lambda: self.switch_map_topic("/map"))
        self.btn_costmap = QPushButton("Costmap")
        self.btn_costmap.clicked.connect(lambda: self.switch_map_topic("/global_costmap/costmap"))
        
        # 默认高亮 /map
        self.btn_map.setStyleSheet("background-color: #2563eb; color: white;")
        
        topic_layout.addWidget(self.btn_map)
        topic_layout.addWidget(self.btn_costmap)
        topic_group.setLayout(topic_layout)
        control_layout.addWidget(topic_group)

        # --- 地图与文件 ---
        file_group = QGroupBox("地图文件")
        file_layout = QGridLayout()
        file_layout.setSpacing(6)
        
        btn_switch = QPushButton("切换地图")
        btn_switch.clicked.connect(self.open_map)
        file_layout.addWidget(btn_switch, 0, 0)

        btn_load = QPushButton("加载工位")
        btn_load.clicked.connect(self.load_points)
        file_layout.addWidget(btn_load, 0, 1)

        btn_open_pgm = QPushButton("打开本地 PGM")
        btn_open_pgm.clicked.connect(self.open_local_pgm)
        file_layout.addWidget(btn_open_pgm, 1, 0)

        btn_save_pgm = QPushButton("保存本地 PGM")
        btn_save_pgm.clicked.connect(self.save_local_pgm)
        file_layout.addWidget(btn_save_pgm, 1, 1)

        self.btn_pgm_edit = QPushButton("像素编辑：关")
        self.btn_pgm_edit.setCheckable(True)
        self.btn_pgm_edit.toggled.connect(self.set_pgm_edit_mode)
        file_layout.addWidget(self.btn_pgm_edit, 2, 0)

        pgm_tools = QHBoxLayout()
        self.pgm_tool_combo = QComboBox()
        self.pgm_tool_combo.addItem("绘制（黑）", "draw")
        self.pgm_tool_combo.addItem("擦除（白）", "erase")
        self.pgm_tool_combo.currentIndexChanged.connect(self.update_pgm_brush)
        self.pgm_brush_size = QSpinBox()
        self.pgm_brush_size.setRange(1, 50)
        self.pgm_brush_size.setValue(5)
        self.pgm_brush_size.valueChanged.connect(self.update_pgm_brush)
        pgm_tools.addWidget(self.pgm_tool_combo)
        pgm_tools.addWidget(QLabel("笔刷"))
        pgm_tools.addWidget(self.pgm_brush_size)
        file_layout.addLayout(pgm_tools, 2, 1)
        
        file_group.setLayout(file_layout)
        control_layout.addWidget(file_group)

        # --- 工位列表 ---
        self.points_group = QGroupBox("工位点位")
        points_layout = QVBoxLayout()
        points_layout.setSpacing(6)
        
        self.points_list = QListWidget()
        self.points_list.setFixedHeight(250) # 进一步增加高度以适配大字号
        self.points_list.itemClicked.connect(self.on_point_selected)
        self.points_list.itemDoubleClicked.connect(self.rename_point)
        points_layout.addWidget(self.points_list)

        
        pts_btn_layout = QHBoxLayout()
        btn_del = QPushButton("删除")
        btn_del.clicked.connect(self.delete_point)
        btn_save_pts = QPushButton("保存")
        btn_save_pts.clicked.connect(self.save_points)
        btn_teach = QPushButton("示教")
        btn_teach.setStyleSheet("background-color: #16a34a; color: white; border: none; font-weight: bold;")
        btn_teach.clicked.connect(self.teach_current_point)
        
        pts_btn_layout.addWidget(btn_del)
        
        btn_rename = QPushButton("改名")
        btn_rename.clicked.connect(self.rename_point)
        pts_btn_layout.addWidget(btn_rename)

        pts_btn_layout.addWidget(btn_save_pts)

        pts_btn_layout.addWidget(btn_teach)
        points_layout.addLayout(pts_btn_layout)
        
        self.points_group.setLayout(points_layout)
        control_layout.addWidget(self.points_group)

        # --- 导航控制 ---
        nav_group = QGroupBox("控制指令")
        # ... (保持原样)
        nav_layout = QGridLayout()
        nav_layout.setSpacing(6)

        self.btn_mapping = QPushButton("建图模式")
        self.btn_mapping.clicked.connect(self.start_mapping)
        nav_layout.addWidget(self.btn_mapping, 0, 0)

        btn_save_map = QPushButton("保存地图")
        btn_save_map.clicked.connect(self.save_map)
        nav_layout.addWidget(btn_save_map, 0, 1)

        btn_update_mapping = QPushButton("局部更新地图")
        btn_update_mapping.clicked.connect(self.start_update_mapping)
        nav_layout.addWidget(btn_update_mapping, 1, 0)

        self.btn_set_pose = QPushButton("重定位")
        self.btn_set_pose.clicked.connect(self.start_setting_pose)
        nav_layout.addWidget(self.btn_set_pose, 1, 1)

        
        btn_pub_one = QPushButton("单点导航")
        btn_pub_one.clicked.connect(self.publish_selected_point)
        nav_layout.addWidget(btn_pub_one, 2, 0)

        btn_pub_all = QPushButton("队列导航")
        btn_pub_all.clicked.connect(self.publish_all_point)
        nav_layout.addWidget(btn_pub_all, 2, 1)

        btn_check_all_reachable = QPushButton("检查所有点位")
        btn_check_all_reachable.clicked.connect(self.check_all_points_reachability)
        nav_layout.addWidget(btn_check_all_reachable, 3, 0)

        btn_home = QPushButton("返航充电")
        btn_home.clicked.connect(self.publish_go_home)
        nav_layout.addWidget(btn_home, 3, 1)
        
        btn_cancel = QPushButton("取消导航")
        btn_cancel.setStyleSheet("color: #dc2626; border: 1px solid #f87171; font-weight: bold;")
        btn_cancel.clicked.connect(self.request_cancel_navigation)
        nav_layout.addWidget(btn_cancel, 4, 0, 1, 2) # Occupy two columns
        
        nav_group.setLayout(nav_layout)
        control_layout.addWidget(nav_group)

        # --- 使用帮助按钮 ---
        btn_help = QPushButton("💡 使用帮助")
        btn_help.setStyleSheet("background-color: #f8fafc; color: #1e293b; border: 2px solid #e2e8f0; font-size: 16px;")
        btn_help.clicked.connect(self.show_help)
        control_layout.addWidget(btn_help)

        
        # --- 状态与视图 ---
        bottom_group = QGroupBox("状态与视图")
        bottom_layout = QVBoxLayout()
        bottom_layout.setSpacing(4)
        
        zoom_layout = QHBoxLayout()
        btn_style = "min-height: 40px; font-size: 16px;" 
        btn_z_in = QPushButton("＋")
        btn_z_in.setStyleSheet(btn_style)
        btn_z_in.clicked.connect(self.zoom_in)
        btn_z_out = QPushButton("－")
        btn_z_out.setStyleSheet(btn_style)
        btn_z_out.clicked.connect(self.zoom_out)
        btn_z_reset = QPushButton("还原")
        btn_z_reset.setStyleSheet(btn_style)
        btn_z_reset.clicked.connect(self.zoom_reset)
        zoom_layout.addWidget(btn_z_in)
        zoom_layout.addWidget(btn_z_out)
        zoom_layout.addWidget(btn_z_reset)
        bottom_layout.addLayout(zoom_layout)
        
        # 坐标显示 (合并成一行，靠左)
        coord_layout = QHBoxLayout()
        coord_layout.addWidget(QLabel("坐标:"))
        self.coord_label = QLabel("0,0,0")
        self.coord_label.setObjectName("coord_val") # 恢复高亮样式
        coord_layout.addWidget(self.coord_label)
        coord_layout.addStretch() # 强制靠左
        bottom_layout.addLayout(coord_layout)
        
        status_box = QHBoxLayout()
        status_box.addWidget(QLabel("状态:"))
        self.nav_status_label = QLabel("就绪")
        self.nav_status_label.setStyleSheet("color: #5cb85c; font-weight: bold;")
        status_box.addWidget(self.nav_status_label)
        status_box.addStretch()
        bottom_layout.addLayout(status_box)

        depth_box = QHBoxLayout()
        depth_box.addWidget(QLabel("Depth:"))
        self.depth_status_label = QLabel("Depth: --")
        self.depth_status_label.setStyleSheet("color: #64748b; font-weight: bold;")
        self.depth_status_label.setToolTip("深度相机 pipeline 健康状态（点击导航前参考）")
        depth_box.addWidget(self.depth_status_label)
        depth_box.addStretch()
        bottom_layout.addLayout(depth_box)
        
        bottom_group.setLayout(bottom_layout)
        control_layout.addWidget(bottom_group)

        # --- 系统日志 (穿透显示) ---
        log_group = QGroupBox("系统日志 (监控)")
        log_layout = QVBoxLayout()
        self.log_display = QListWidget()
        self.log_display.setFixedHeight(120)
        self.log_display.setStyleSheet("font-size: 13px; color: #475569; background-color: #f8fafc;")
        log_layout.addWidget(self.log_display)
        log_group.setLayout(log_layout)
        # control_layout.addWidget(log_group)

        control_layout.addStretch()
        
        # --- 右侧显示区 ---
        right_panel = QWidget()
        right_layout = QVBoxLayout(right_panel)
        right_layout.setContentsMargins(0, 0, 0, 0)
        right_layout.setSpacing(4)
        
        # 右侧地图
        self.map_label = MapLabel()
        self.map_label.setMouseTracking(True)
        self.map_label.set_right_click_callback(self.map_right_clicked)
        self.map_label.set_point_list(self.points)
        self.map_label.signal_point_moved.connect(self.refresh_points_list)
        right_layout.addWidget(self.map_label, 1) # 让地图占据剩余空间
        
        splitter = QSplitter(Qt.Horizontal)
        splitter.addWidget(scroll_area)
        splitter.addWidget(right_panel)
        splitter.setSizes([400, 800]) # 调整初始比例
        main_layout.addWidget(splitter)
        
        self.statusBar().showMessage("就绪：左键拖拽，右键采样")

    def _apply_localization_state(self, payload):
        """Cache readiness and keep the UI explicit while localization is unsafe."""
        was_ready = self._localization_ready
        snapshot = _localization_snapshot(payload)
        self._localization_status = snapshot
        self._localization_ready = snapshot['navigation_ready']
        if self._localization_ready:
            self.nav_status_label.setToolTip('定位已就绪')
            if not was_ready:
                self.statusBar().showMessage('定位已就绪，可以执行导航', 3000)
        else:
            text = _localization_status_text(snapshot)
            self._apply_nav_status(text, 'color: #d97706; font-weight: bold;')
            self.nav_status_label.setToolTip(
                _format_localization_details(snapshot))
            self.statusBar().showMessage(text)
        return snapshot

    def _apply_navigation_state(self, payload):
        snapshot = self._apply_localization_state(payload)
        if snapshot['navigation_ready']:
            self._apply_nav_status(*self._format_nav_status(payload))

    def _mark_localization_pending(self, error_code, message, reason=''):
        localization = dict(
            self._localization_status.get('localization') or {})
        for key in ('error_code', 'message', 'reason', 'relocalization'):
            localization.pop(key, None)
        localization['navigation_ready'] = False
        localization['pose_trusted'] = False
        if error_code == 'relocalization_pending':
            localization['mode'] = 'manual_initial_pose_pending'
        elif error_code == 'startup_localization_pending':
            localization['mode'] = 'navigation_local_initializing'
        self._apply_localization_state({
            'error_code': error_code,
            'message': message,
            'reason': reason,
            'localization': localization,
        })

    def _ensure_localization_ready(self, action_label):
        if self._localization_ready:
            return True
        detail = _format_localization_details(self._localization_status)
        text = (
            f'{action_label}未发送：'
            f'{_localization_status_text(self._localization_status)}')
        self.statusBar().showMessage(text)
        QMessageBox.warning(
            self,
            '定位未就绪',
            f'{text}。\n\n{detail}\n\n'
            '请等待状态栏显示“定位已就绪”；若提示需要手动重定位，'
            '请在地图中重新指定机器人位置。',
        )
        return False

    def _format_nav_status(self, res):
        """将 /nav_state 响应转为显示文案与样式。"""
        state = res.get('state', 'IDLE')
        nav = res.get('navigation') or {}
        phase = nav.get('phase', 'idle')
        nav2_active = nav.get('nav2_active', False)
        docking_status = res.get('docking_status')
        charge_active = res.get('charge_signal_active', False)

        status_map = {
            "IDLE": ("空闲", "color: #5cb85c;"),
            "WAITING_NAV2": ("正在激活导航服务...", "color: #f0ad4e;"),
            "NAVIGATING": ("正在导航中...", "color: #5bc0de;"),
            "DOCKING": ("正在对接充电桩...", "color: #f0ad4e;"),
            "LEAVE_CHARGER": ("正在离开充电桩...", "color: #f0ad4e;"),
            "CANCELLING": ("正在取消...", "color: #d9534f;"),
            "ERROR": ("机器人异常", "color: #d9534f;"),
            "CHARGING": ("正在充电...", "color: #9b59b6;"),
        }

        if state == "NAVIGATING":
            if phase == "nav2" and not nav2_active:
                return ("等待 Nav2 响应...", "color: #5bc0de;")
            return status_map["NAVIGATING"]

        if state == "DOCKING" and docking_status:
            dock_labels = {
                "APPROACHING": "正在接近充电桩...",
                "ROTATING": "正在调整对接角度...",
                "DOCKING": "正在对接充电桩...",
            }
            text = dock_labels.get(docking_status, status_map["DOCKING"][0])
            return (text, status_map["DOCKING"][1])

        if state == "CHARGING" or charge_active or docking_status == "CHARGING":
            return status_map["CHARGING"]

        return status_map.get(state, ("未知状态", "color: #aaaaaa;"))

    def _apply_nav_status(self, text, style):
        self._nav_status_cache = (text, style)
        self.nav_status_label.setText(text)
        self.nav_status_label.setStyleSheet(style)

    @pyqtSlot(str, str, str)
    def _on_depth_status(self, text, style, tooltip):
        self._apply_depth_status(text, style, tooltip or None)

    def _format_depth_status_display(self, payload):
        state = payload.get('state', 'unknown')
        status_age = payload.get('status_age')
        age_text = f"{status_age:.1f}s" if isinstance(status_age, (int, float)) else "--"
        if state == 'ready':
            return (f"Depth: Ready ({age_text})", "color: #16a34a; font-weight: bold;")
        if state == 'false_obstacle':
            return ("Depth: False Obstacle", "color: #ea580c; font-weight: bold;")
        if state == 'stale':
            return (f"Depth: Stale ({age_text})", "color: #dc2626; font-weight: bold;")
        return (f"Depth: Not Ready ({age_text})", "color: #dc2626; font-weight: bold;")

    def _apply_depth_status(self, text, style, tooltip=None):
        self._depth_status_cache = (text, style)
        self.depth_status_label.setText(text)
        self.depth_status_label.setStyleSheet(style)
        if tooltip:
            self.depth_status_label.setToolTip(tooltip)

    def _fetch_depth_status(self):
        try:
            resp = requests.get(
                f"{self.api_base_url}/depth_obstacle_status",
                timeout=self._nav_api_timeout,
            )
            if resp.status_code != 200:
                return None
            payload = resp.json()
            text, style = self._format_depth_status_display(payload)
            detail_bits = []
            for key in (
                'pipeline_ready', 'input_hz', 'output_hz', 'output_points',
                'front_corridor_points', 'reason',
            ):
                if key in payload:
                    detail_bits.append(f"{key}={payload[key]}")
            return text, style, " | ".join(detail_bits) if detail_bits else None
        except Exception:
            return None

    def _handle_navigation_api_failure(self, res, action_label):
        error_info = res.get('error', '未知错误') if res else '无法连接服务器'
        self.signal_status_message.emit(f"{action_label}失败: {error_info}")

        if _is_localization_failure(res):
            snapshot = _localization_snapshot(res)
            self.signal_poll_result.emit('localization_failure', res)
            self.signal_show_critical.emit(
                '定位未就绪',
                f"{action_label}未执行。\n\n"
                f"{_format_localization_details(snapshot)}\n\n"
                '请等待状态栏显示“定位已就绪”；若错误要求手动重定位，'
                '请在地图中重新指定机器人位置。',
            )
            return

        depth_errors = {'depth_obstacles_not_ready', 'depth_false_obstacle'}
        if isinstance(res, dict) and res.get('error') in depth_errors:
            depth_status = res.get('depth_status') or {}
            if res.get('error') == 'depth_false_obstacle':
                ui_state = 'false_obstacle'
            elif depth_status.get('reason') == 'stale':
                ui_state = 'stale'
            else:
                ui_state = 'not_ready'
            text, style = self._format_depth_status_display({
                'state': ui_state,
                'status_age': depth_status.get('status_age'),
            })
            detail_bits = [
                f"{key}={depth_status[key]}"
                for key in (
                    'reason', 'status_age', 'pipeline_ready', 'input_hz',
                    'output_hz', 'output_points', 'front_corridor_points',
                )
                if key in depth_status
            ]
            self.signal_depth_status.emit(
                text, style, " | ".join(detail_bits) if detail_bits else "")

            now = time.time()
            error_code = res.get('error')
            if (
                error_code != self._last_depth_popup_error or
                now >= self._depth_popup_suppress_until
            ):
                self._last_depth_popup_error = error_code
                self._depth_popup_suppress_until = now + 30.0
                detail = "\n".join(detail_bits) if detail_bits else error_info
                self.signal_show_critical.emit(
                    "深度状态",
                    f"{action_label}被拒绝：{error_info}\n\n{detail}\n\n"
                    "右上角 Depth 状态栏会持续显示；30 秒内不会重复弹窗。",
                )
            return

        self.signal_show_critical.emit("错误", f"{action_label}失败: {error_info}")

    def poll_navigation_state(self):
        """Schedule status requests without blocking the Qt event loop."""
        self._submit_poll('status', self._fetch_navigation_state)

    def _fetch_navigation_state(self):
        depth = self._fetch_depth_status()
        try:
            resp = requests.get(
                f"{self.api_base_url}/nav_state",
                timeout=self._nav_api_timeout,
            )
            if resp.status_code != 200:
                return depth, None
            nav = resp.json()
        except Exception:
            # 短暂超时/繁忙时不改状态栏，继续显示上次真实状态
            nav = None
        return depth, nav

    def update_logs(self):
        """从服务器获取最近日志并更新"""
        res = self.call_api('/logs', method='GET')
        if res and 'logs' in res:
            new_logs = res['logs']
            # 获取当前已显示的最后一条日志
            current_count = self.log_display.count()
            last_shown = self.log_display.item(current_count - 1).text() if current_count > 0 else ""
            
            # 只添加新的日志
            to_add = []
            found_last = False if last_shown else True
            for log in new_logs:
                if not found_last:
                    if log == last_shown:
                        found_last = True
                    continue
                to_add.append(log)
            
            if to_add:
                for log in to_add:
                    item = QListWidgetItem(log)
                    if "ERROR" in log: item.setForeground(QColor("#dc2626"))
                    elif "WARN" in log: item.setForeground(QColor("#d97706"))
                    self.log_display.addItem(item)
                
                # 自动滚动到底部
                self.log_display.scrollToBottom()
                
                # 限制显示数量
                while self.log_display.count() > 100:
                    self.log_display.takeItem(0)

    def save_map(self):
        # self.file_name = self.map_name_edit.text() // 改成默认名字
        res = self.call_api('/save_map', data={'map_name': self.file_name})

        if res and res.get('status') == 'success':
            self.is_mapping_active = False
            if hasattr(self, 'btn_mapping'):
                self.btn_mapping.setEnabled(True)
                self.btn_mapping.setText('建图模式')
            if res.get('requires_map_reload'):
                self._mark_localization_pending(
                    'map_reload_required',
                    '地图已保存，重新加载地图并完成定位后才能导航',
                    f'地图={self.file_name}',
                )
            QMessageBox.information(
                self, "INFO", res.get('message') or "地图保存成功")
            return

        if res and (
                res.get('requires_map_reload')
                or res.get('error_code')
                == 'map_save_not_allowed_in_localization'):
            self.is_mapping_active = False
        if not res:
            detail = (
                "无法连接服务器或请求超时；客户端保留当前建图状态，"
                "请检查服务端日志后再操作。")
        else:
            detail = res.get('message') or res.get('error') or '未知错误'
            if res.get('error_code'):
                detail += f"\n错误码: {res['error_code']}"
            if res.get('reason') and res['reason'] not in detail:
                detail += f"\n原因: {res['reason']}"
        QMessageBox.warning(self, "地图保存失败", detail)

    def request_cancel_navigation(self):
        """向服务端发送取消导航的请求"""
        # 使用之前定义的 call_api 工具方法
        res = self.call_api('/cancel_navigation', method='POST')
        
        if res and res.get('status') == 'success':
            self.nav_status_label.setText("导航状态: 已取消")
            self.statusBar().showMessage("导航任务已取消", 3000)
        else:
            QMessageBox.warning(self, "错误", "取消导航失败，请检查服务端连接")


    def publish_selected_point(self):
        """下发单点导航任务，包含自动可达性检测"""
        if self.selected_point_index is None: 
            QMessageBox.warning(self, "提示", "请先在列表中选中一个点位")
            return
        if not self._ensure_localization_ready("单点导航"):
            return
        point = self.points[self.selected_point_index]
        
        self.signal_status_message.emit(f"正在准备前往 {point.tag}，正进行自动路经校验...")
        
        # 定义执行逻辑以便在线程中运行
        def do_navigation():
            nav_data = {
                'pose': {'x': point.point.x, 'y': point.point.y, 'theta': point.point.z}
            }
            self.signal_status_message.emit(f"正在启动导航前往 {point.tag}...")
            res_nav = self.call_api('/navigate_to_pose', data=nav_data)
            
            if res_nav and res_nav.get('status') == 'success':
                self.signal_status_message.emit(f"导航已启动：前往 {point.tag}")
                self.signal_nav_status.emit(f"前往 {point.tag}")
            else:
                self._handle_navigation_api_failure(res_nav, "导航请求")

        # 使用线程避免阻塞UI
        Thread(target=do_navigation, daemon=True).start()
    
    def check_all_points_reachability(self):
        """一键测试列表中所有的点位是否可达"""
        if not self.points:
            QMessageBox.warning(self, "提示", "工位列表为空")
            return
            
        def do_batch_check():
            # 获取tag_0作为起点 (如果存在)
            home_pt = next((pt for pt in self.points if pt.tag == "tag_0"), None)
            start_pose = {'x': home_pt.point.x, 'y': home_pt.point.y} if home_pt else None
            
            unreachable_tags = []
            total = len(self.points)
            for i, pt in enumerate(self.points):
                self.signal_status_message.emit(f"正在校验 ({i+1}/{total}): {pt.tag}...")
                data = {
                    'pose': {'x': pt.point.x, 'y': pt.point.y, 'theta': pt.point.z},
                    'start_pose': start_pose
                }
                res = self.call_api('/check_reachability', data=data)
                is_reachable = False
                if res and res.get('status') == 'success':
                    is_reachable = res.get('reachable', False)
                    pt.reachable = is_reachable
                else:
                    # 连连接失败设置为不可达
                    pt.reachable = False
                
                if not is_reachable:
                    unreachable_tags.append(pt.tag)
            
            # 主线程更新UI
            self.signal_refresh_list.emit()
            self.signal_status_message.emit("全场点位校验完成")
            
            if not unreachable_tags:
                self.signal_show_info.emit("提示", "恭喜！所有工位均验证为可达。")
            else:
                self.signal_show_warning.emit("校验报告", f"检测到以下 {len(unreachable_tags)} 个工位不可达，请清理路径或调整位姿：\n\n" + ", ".join(unreachable_tags))
            
            print("INFO: All points checked.")

        Thread(target=do_batch_check, daemon=True).start()

    def publish_go_home(self):
        """发布返航充电任务，包含自动检测"""
        home_tag = "tag_0"
        home_point = next((pt for pt in self.points if pt.tag == home_tag), None)
        if not home_point:
            QMessageBox.warning(self, "警告", f"未找到工位 {home_tag}，无法返航")
            return
        if not self._ensure_localization_ready("返航请求"):
            return
            
        def do_home_nav():
            self.signal_status_message.emit(f"正启动返航任务...")
            check_data = {'pose': home_point.to_dict()}
            res = self.call_api('/go_home', data=check_data)
            if res and res.get('status') == 'success':
                self.signal_status_message.emit(f"已发送返航充电({home_tag})请求")
                self.signal_nav_status.emit(f"返航至 {home_tag}")
            else:
                self._handle_navigation_api_failure(res, "返航请求")

        Thread(target=do_home_nav, daemon=True).start()

    def publish_all_point(self):
        """发布系列导航任务（多点跟随），若有点不可达则拦截并报错"""
        if not self.points:
            QMessageBox.warning(self, "警告", "工位列表为空，无法发布任务")
            return
        if not self._ensure_localization_ready("队列导航"):
            return

        def do_batch_nav():
            # 清除测试路径
            self.map_label.update_nav_path([])
            
            queue_points = [pt for pt in self.points if pt.tag != "tag_0"]
            home_point = next((pt for pt in self.points if pt.tag == "tag_0"), None)
            if len(queue_points) != len(self.points):
                self.signal_status_message.emit("队列导航将以非 tag_0 点位为巡检目标，并在任务完成后自动返回 tag_0。")

            if not queue_points:
                self.signal_show_warning.emit("提示", "当前只有充电点 tag_0，没有可执行的队列点位。")
                return

            waypoints = []
            for pt in queue_points:
                waypoints.append({
                    'tag': pt.tag,
                    'x': pt.point.x,
                    'y': pt.point.y,
                    'theta': pt.point.z
                })
            
            self.signal_status_message.emit("正在启动多点队列任务...")
            
            # 调用 API 发送任务
            payload = {'pose': waypoints}
            if home_point:
                payload['home_pose'] = home_point.to_dict()
            res = self.call_api('/follow_waypoints', method='POST', data=payload)

            if res and res.get('status') == 'success':
                self.signal_nav_status.emit("执行中: 多点任务")
                self.signal_status_message.emit(f"多点导航已启动")
            else:
                self._handle_navigation_api_failure(res, "多点导航")

        # 使用线程异步执行，避免界面卡死
        Thread(target=do_batch_nav, daemon=True).start()



    # --- Manual Control Helpers ---
    def start_moving(self, linear_x, angular_z):
        self.current_move_cmd = (linear_x, angular_z)
        self.move_timer.start(100) # 10Hz
    
    def stop_moving(self):
        self.move_timer.stop()
        self.publish_cmd_vel(0.0, 0.0)
        
    def _on_move_timer(self):
        lx, az = self.current_move_cmd
        self.publish_cmd_vel(lx, az)
        
    def publish_cmd_vel(self, linear_x, angular_z):
        if not self.cmd_vel_talker or not self.ros_client.is_connected:
            return
            
        msg = roslibpy.Message({
            'linear': {'x': linear_x, 'y': 0.0, 'z': 0.0},
            'angular': {'x': 0.0, 'y': 0.0, 'z': angular_z}
        })
        self.cmd_vel_talker.publish(msg)
    def start_mapping(self):
        if self.is_mapping_active:
            QMessageBox.warning(self, "警告", "当前已处于建图模式，请勿重复操作！")
            return
        if self._mapping_request_in_progress:
            self.statusBar().showMessage('建图模式正在启动，请勿重复点击')
            return

        self._mapping_request_in_progress = True
        self.btn_mapping.setEnabled(False)
        self.btn_mapping.setText('启动建图中...')
        self.statusBar().showMessage('正在请求切换到建图模式...')

        def do_start_mapping():
            res = self.call_api('/start_mapping', timeout=5.0)
            if not res or res.get('accepted') is not True:
                detail = '无法连接服务端或建图请求被拒绝'
                if isinstance(res, dict):
                    detail = res.get('error') or res.get('message') or detail
                self.signal_mapping_ui.emit('ERROR', False, detail)
                return

            self.signal_status_message.emit('建图请求已接受，等待 Cartographer 首个节点...')
            deadline = time.monotonic() + 25.0
            last_state = res.get('state', 'MAPPING_STARTING')
            last_error = ''
            while time.monotonic() < deadline:
                status = self.call_api('/slam_state', method='GET', timeout=2.0)
                if isinstance(status, dict):
                    last_state = status.get('state', last_state)
                    last_error = status.get('error') or ''
                    if last_state == 'MAPPING':
                        self.signal_mapping_ui.emit(
                            'MAPPING', True, 'Cartographer 已产生首个建图节点，进入建图模式')
                        return
                    if last_state == 'MAPPING_ERROR':
                        self.signal_mapping_ui.emit(
                            'ERROR', False, last_error or 'Cartographer 建图启动失败')
                        return
                time.sleep(0.5)

            self.signal_mapping_ui.emit(
                'ERROR', False,
                f'建图启动超时，最后状态={last_state} {last_error}'.strip())

        Thread(target=do_start_mapping, daemon=True).start()

    def start_update_mapping(self):
        if self.is_mapping_active:
            QMessageBox.warning(self, "警告", "当前已处于建图模式，请勿重复操作！")
            return

        # 原：self.navigation_manager.start_mapping_launch()
        res = self.call_api('/update_mapping', data={'map_name': self.file_name})

        if res and res.get('status') == 'success':
            self.is_mapping_active = True
            QMessageBox.information(self, "info", "已进入局部地图更新模式。请确认现在机器人处于正确位置。保存地图时会自动覆盖旧地图。")
        else:
            QMessageBox.critical(self, "错误", "失败。请检查服务端日志获取更多信息。")

    def map_right_clicked(self, map_x, map_y, theta=0.0):
        """右键点击地图：生成点并发布，或设定初始位姿"""
        if self.is_setting_pose:
            self.send_initial_pose(map_x, map_y, theta)
            self.is_setting_pose = False
            self.map_label.is_setting_pose = False
            self.btn_set_pose.setText("重定位")
            self.btn_set_pose.setStyleSheet("")
            return

        # 创建PointWithTag对象
        new_point = PointWithTag(
            tag=self.auto_increment_tag(),
            x=map_x,
            y=map_y,
            z=theta,  # 使用传递的角度
        )
        
        self.points.append(new_point)
        self.refresh_points_list()
        self.statusBar().showMessage(f"已添加点：{new_point.tag} ({map_x:.2f}, {map_y:.2f}, {theta:.2f})")

    def start_setting_pose(self):
        """进入/退出重定位模式"""
        self.is_setting_pose = not self.is_setting_pose
        self.map_label.is_setting_pose = self.is_setting_pose
        if self.is_setting_pose:
            self.btn_set_pose.setText("右键指定机器人位置")
            self.btn_set_pose.setStyleSheet("background-color: #fef08a; color: #854d0e; font-weight: bold;")
            self.statusBar().showMessage("重定位：请在地图上右键按下并拖拽以指定方向")
        else:
            self.btn_set_pose.setText("重定位")
            self.btn_set_pose.setStyleSheet("")
            self.statusBar().showMessage("已退出重定位模式")

    def send_initial_pose(self, x, y, theta):
        """发送初始位姿到服务端"""
        try:
            url = f"http://{self.default_ip}:{self.api_port}/set_initial_pose"
            payload = {
                'pose': {
                    'x': x,
                    'y': y,
                    'theta': theta
                }
            }
            response = requests.post(url, json=payload, timeout=5)
            if response.status_code == 200:
                result = response.json()
                if result.get('status') == 'pending':
                    self._mark_localization_pending(
                        'relocalization_pending',
                        '重定位请求已提交，正在进行扫描匹配验证',
                        result.get('reason') or 'pending',
                    )
                    QMessageBox.information(
                        self, "验证中",
                        "重定位请求已提交。你给出的是局部搜索中心；系统会在附近寻找更优匹配，"
                        "并通过第二次严格扫描校验后才应用实际位姿。")
                else:
                    self.statusBar().showMessage(
                        f"初始位姿设定成功: x={x:.2f}, y={y:.2f}, theta={theta:.2f}")
                    QMessageBox.information(self, "成功", "初始位姿已设定。")
            else:
                QMessageBox.warning(self, "失败", f"设定初始位姿失败: {response.text}")
        except Exception as e:
            QMessageBox.critical(self, "错误", f"连接服务端失败: {e}")


    
    def open_map(self):
        """打开YAML地图文件（保持原有逻辑）"""
        file_path, _ = QFileDialog.getOpenFileName(
            self, "打开地图文件", self.base_dir.rstrip(os.sep), "YAML文件 (*.yaml)")
        
        if file_path and file_path.endswith('.yaml'):
            self.file_name = os.path.splitext(os.path.basename(file_path))[0]
            # 通过 API 通知服务端切换地图
            res = self.call_api('/change_map', data={'map_name': self.file_name})
            if res and res.get('status') == 'success':
                self._mark_localization_pending(
                    'startup_localization_pending',
                    '地图已切换，正在重新建立定位',
                    f'地图={self.file_name}',
                )
            elif res and res.get('error'):
                QMessageBox.critical(self, "切换地图失败", f"{res.get('error')}")

    def open_local_pgm(self):
        """仅从本机打开 PGM，不向机器人发送地图切换请求。"""
        path, _ = QFileDialog.getOpenFileName(
            self, "打开本地 PGM", self.base_dir.rstrip(os.sep), "PGM 文件 (*.pgm)")
        if not path:
            return
        image = QImage(path).convertToFormat(QImage.Format_Grayscale8)
        if image.isNull():
            QMessageBox.warning(self, "打开失败", f"无法读取 PGM 文件：{path}")
            return
        self.map_label.original_pixmap = QPixmap.fromImage(image)
        self.map_label.pgm_history.clear()
        self.local_pgm_path = path
        self.map_label.update()
        self.statusBar().showMessage(f"已打开本地 PGM：{path}")

    def save_local_pgm(self):
        """将当前画布写入本机 PGM；不上传、不同步也不调用机器人 API。"""
        if not self.map_label.original_pixmap:
            QMessageBox.warning(self, "提示", "请先打开或加载一张地图")
            return
        default_path = getattr(self, 'local_pgm_path', '')
        path, _ = QFileDialog.getSaveFileName(
            self, "保存本地 PGM", default_path, "PGM 文件 (*.pgm)")
        if not path:
            return
        if not path.lower().endswith('.pgm'):
            path += '.pgm'
        image = self.map_label.original_pixmap.toImage().convertToFormat(QImage.Format_Grayscale8)
        if not image.save(path, 'PGM'):
            QMessageBox.warning(self, "保存失败", f"无法写入 PGM 文件：{path}")
            return
        self.local_pgm_path = path
        self.statusBar().showMessage(f"已保存本地 PGM：{path}")

    def set_pgm_edit_mode(self, enabled):
        self.map_label.set_pgm_edit_mode(enabled)
        self.btn_pgm_edit.setText("像素编辑：开" if enabled else "像素编辑：关")
        if enabled:
            self.statusBar().showMessage("像素编辑：左键绘制，右键拖拽平移，Ctrl+Z 撤销")

    def update_pgm_brush(self):
        self.map_label.set_pgm_brush(
            self.pgm_tool_combo.currentData(), self.pgm_brush_size.value())

    def undo_pgm_edit(self):
        if self.map_label.undo_pgm_edit():
            self.statusBar().showMessage("已撤销上一次像素编辑")
    
    def update_map_display(self):
        """仅触发重绘，不修改原始地图，保留缩放状态"""
        # if self.map_pixmap is not None:
        self.map_label.update()  # 调用MapLabel的update()触发paintEvent

    def show_help(self):
        """显示使用帮助对话框"""
        help_text = (
            "<div style='font-size: 20px; line-height: 1.5;'>"
            "<b>1. 点位管理:</b>"
            "<ul>"
            "   <li><b>添加点位:</b> 在地图上<b>点击右键并拖拽</b>。按下确定位置，拖拽确定机器人朝向，松开即可创建。</li>"
            "   <li><b>修改位置:</b> 直接用<b>左键点击并拖拽</b>已有的绿色圆点。</li>"
            "   <li><b>删除:</b> 选中列表项后点击“删除”按钮删除点位。</li>"
            "   <li><b>重命名:</b> <b>双击</b>列表中的点位，或选中后点击“改名”按钮。</li>"
            "   <li><b>保存:</b> 点击“保存”按钮，将列表中的点位持久化到文件中。</li>"
            "   <li><b>示教:</b> 点击“示教”将机器人当前位姿记录为新点位。</li>"
            "   <li><b>其他说明:</b> tag_0在系统中默认为充电点位,该点位部署时机器人应面向充电桩，距离约30-50厘米。</li>"
            "</ul>"
            "<b>2. 导航控制:</b>"
            "<ul>"
            "   <li><b>单点导航:</b> 在点位列表中选中一个点位后点击“单点导航”按钮直接派发任务。</li>"
            "   <li><b>队列导航:</b> 按照点位列表中的顺序直接派发一系列导航任务。</li>"
            "   <li><b>检查可达性:</b> <b>手动</b>检测列表中所有点位相对于 <b>tag_0</b> (充电桩) 的静态地图可达性。</li>"
            "   <li><b>建图模式:</b> 机器人进入建图模式，可以开始建图。（建图时可关闭此窗口，不影响功能执行。再次打开后直接点击“保存地图”即可）</li>"
            "   <li><b>保存地图:</b> 保存当前建图结果。如需开始导航任务，需重启机器人或点击切换地图。</li>"
            "   <li><b>局部建图模式:</b> 机器人进入局部建图模式，在当前地图的基础上进行局部更新地图。（局部建图时可关闭此窗口，不影响功能执行。再次打开后直接点击“保存地图”即可）</li>"
            "   <li><b>重定位:</b> 点击按钮后，在地图上<b>右键拖拽</b>，告知机器人它当前在地图上的实际位置和朝向。</li>"
            "</ul>"
            "<b>3. 视图操作:</b>"
            "<ul>"
            "   <li><b>缩放:</b> 使用鼠标滚轮或底部的“＋/－”按钮。</li>"
            "   <li><b>平移:</b> 按住鼠标左键（在非点位区域）并移动。</li>"
            "   <li><b>切换话题:</b> Costmap模式会显示膨胀后的代价地图（由于数据量大，长时间使用会累积延迟，建议仅在需要时切换）。</li>"
            "</ul>"
            "<b>4. 连接与地图文件:</b>"
            "<ul>"
            "   <li>通过 HTTP（端口 <b>2333</b>）与 rosbridge WebSocket（端口 <b>9091</b>）连接机器人；PC 版<b>无需安装 ROS2</b>。</li>"
            "   <li>在顶部「机器人连接」输入 IP 后点击「连接」；PC 启动：<code>python -m map_edit_pc 192.168.42.1</code>；"
            "机器人本机：<code>ros2 run map_edit map_edit_node</code>；远程：<code>ros2 run map_edit map_edit_node -- &lt;IP&gt;</code>。"
            "环境变量：<b>MAP_EDIT_ROBOT_IP</b> / <b>MAP_EDIT_ROSBRIDGE_HOST</b>。</li>"
            "   <li>界面地图优先来自 rosbridge 的 <b>/map</b>；同时从本地地图目录加载默认 yaml/pgm 作为底图"
            "（PC 默认 <b>MAP_EDIT_HOME/maps</b>，机器人默认 <b>ROBOT_MAP_DIR</b> 或 ~/robot_xiaoxin_ws/maps）。</li>"
            "   <li>PC 可从机器人同步地图：<code>./sync_maps_from_robot.sh</code></li>"
            "</ul>"
            "<b>5. 其他说明:</b>"
            "<ul>"
            "   <li>操作过程中如画面发生卡顿，可关闭此窗口后重新打开，不影响建图和导航功能。</li>"
            "   <li>如导航过程中发生异常，为保证数据完整性，请先取消任务，再提取日志包。</li>"
            "</ul>"
            "<b>6. 深度相机状态（Depth）:</b>"
            "<ul>"
            "   <li>左侧「状态与视图」下方显示 <b>Depth: Ready / Not Ready / Stale / False Obstacle</b>，每秒自动刷新。</li>"
            "   <li><b>下发导航前</b>建议确认为 <b>Depth: Ready</b>；整机刚重启时请等待约 10–15 秒。</li>"
            "   <li><b>Not Ready / Stale</b>：深度链路未就绪或状态过期，导航会被拒绝（<code>depth_obstacles_not_ready</code>）。</li>"
            "   <li><b>False Obstacle</b>：正前方约 0.4–1.2 m 有人或障碍物（<code>depth_false_obstacle</code>），请清空通道后再导航。</li>"
            "   <li>深度相关弹窗 <b>30 秒内不重复</b>；详情见状态栏 tooltip 或维护人员查询 <code>/depth_obstacle_status</code>。</li>"
            "</ul>"
            "<b>7. 常见错误说明:</b>"
            "<ul>"
            "   <li>弹窗含义、原因与处理见仓库文档：<b>Readme/map_edit_user_errors_guide.md</b>。</li>"
            "   <li>常见：<code>Robot is busy</code>（先取消导航）、<code>Robot localization is not ready</code>（先重定位）。</li>"
            "</ul>"
            "</div>"
        )
        
        msg = QMessageBox(self)
        msg.setWindowTitle("使用帮助")
        msg.setWindowIcon(self.windowIcon())
        msg.setTextFormat(Qt.RichText)
        msg.setText(help_text)
        # 增加窗口宽度：对内部 QLabel 设置最小宽度
        msg.setStyleSheet("QLabel{ min-width: 800px; }")
        msg.setStandardButtons(QMessageBox.Ok)
        msg.exec_()

    def rename_point(self, item=None):

        """修改点位名称"""
        if not item:
            item = self.points_list.currentItem()
        
        if not item:
            QMessageBox.warning(self, "警告", "请先选择一个点位")
            return
            
        index = self.points_list.row(item)
        if 0 <= index < len(self.points):
            old_tag = self.points[index].tag
            new_tag, ok = QInputDialog.getText(self, "重命名", "请输入新的工位名称:", QLineEdit.Normal, old_tag)
            
            if ok and new_tag:
                self.points[index].tag = new_tag
                self.refresh_points_list()
                self.statusBar().showMessage(f"已将点位 '{old_tag}' 重命名为 '{new_tag}'")

    def refresh_points_list(self):
        """刷新侧边栏点位列表展示"""
        # 记录当前选中行，以便刷新后恢复
        current_row = self.points_list.currentRow()
        if current_row == -1 and self.selected_point_index is not None:
            current_row = self.selected_point_index

        self.points_list.clear()
        for point in self.points:
            # 移动后默认可达状态为True，如果之前由于检测变为False，这里会恢复显示
            status = "" if getattr(point, 'reachable', True) else " [不可达!]"
            self.points_list.addItem(f"{point.tag}: ({point.point.x:.2f}, {point.point.y:.2f}, {point.point.z:.2f}){status}")
        
        # 恢复选中状态
        if 0 <= current_row < self.points_list.count():
            self.points_list.setCurrentRow(current_row)
            self.selected_point_index = current_row
            
        self.update_map_display()

    def update_OccupancyGrid(self, map_data, map_info):
        """更新地图显示"""
        # print("recv map")
        self.map_label.update_OccupancyGrid(map_data, map_info)
    
    def zoom_in(self):
        if self.map_label.original_pixmap:
            self.map_label.current_scale = min(self.map_label.current_scale * 1.2, 5.0)
            self.map_label.update()
    
    def zoom_out(self):
        if self.map_label.original_pixmap:
            self.map_label.current_scale = max(self.map_label.current_scale / 1.2, 0.1)
            self.map_label.update()
    
    def zoom_reset(self):
        if self.map_label.original_pixmap:
            self.map_label.current_scale = 1.0
            self.map_label.offset = QPoint(0, 0)
            self.map_label.update()
    
    def save_points(self):
        if not self.points:
            QMessageBox.warning(self, "警告", "无点可保存")
            return
            
        if not self.point_path:
            self.point_path = self.base_dir + self.file_name + '.json' # 先设置成固定文件名

        try:
            points_data = {
                'timestamp': datetime.now().isoformat(),
                'points': [point.to_dict() for point in self.points]
            }
            with open(self.point_path, 'w', encoding='utf-8') as f:
                json.dump(points_data, f, indent=2, ensure_ascii=False)
            
            self.statusBar().showMessage(f"已保存 {len(self.points)} 个点到：{self.point_path}")
                
        except Exception as e:
            QMessageBox.critical(self, "错误", f"保存点失败：{str(e)}")

    def auto_increment_tag(self):
        """自动递增tag，规则：前缀 + 数字"""
        # 生成新tag
        new_tag = f"{self.tag_prefix}_{self.tag_counter}"
        # 检查新tag是否已存在，如果存在继续递增
        while self._tag_exists(new_tag):
            self.tag_counter += 1
            new_tag = f"{self.tag_prefix}_{self.tag_counter}"
        return new_tag

    def _tag_exists(self, tag):
        """检查tag是否已存在"""
        return any(point.tag == tag for point in self.points)

    def on_point_selected(self, item):
        """点选处理：记录选中的点，等待用户点击确认按钮"""
        current_row = self.points_list.currentRow()
        self.selected_point_index = current_row  
    
    def load_points(self, file_path = None):
        """加载点文件"""
        self.points.clear()  # 清空现有列表
        self.points_list.clear()
        if not file_path:
            file_path, _ = QFileDialog.getOpenFileName(
                self, "打开点文件", self.base_dir.rstrip(os.sep), "JSON文件 (*.json);;CSV文件 (*.csv)")
            
        if file_path and file_path.endswith('.json'):
            try:
                with open(file_path, 'r', encoding='utf-8') as f:
                    data = json.load(f)
                self.point_path = file_path
                self.points.clear()  # 清空现有列表
                for point_data in data.get('points', []):
                    self.points.append(PointWithTag.from_dict(point_data))
                
                # 更新点列表显示
                self.refresh_points_list()
                
            except Exception as e:
                QMessageBox.critical(self, "错误", f"加载点失败：{str(e)}")
        self.update_map_display()
    
    def teach_current_point(self):
        """通过 /odom 获取当前位姿进行示教"""
        if self.robot_pose:
             x, y, theta = self.robot_pose
        else:
            # Fallback
            pass
            
        if self.robot_pose:
            new_point = PointWithTag(
                tag=self.auto_increment_tag(),
                x=self.robot_pose[0], 
                y=self.robot_pose[1], 
                z=self.robot_pose[2]
            )
            self.points.append(new_point)
            self.refresh_points_list()
        else:
             res = self.call_api('/current_pose', method='GET')
             if res and res.get('pose'):
                pose = res['pose']
                new_point = PointWithTag(
                    tag=self.auto_increment_tag(),
                    x=pose['x'], y=pose['y'], z=pose['theta']
                )
                self.points.append(new_point)
                self.update_map_display()
                self.points_list.addItem(f"{new_point.tag}: ({pose['x']:.2f}, {pose['y']:.2f}, {pose['theta']:.2f})")
             else:
                QMessageBox.warning(self, "警告", "尚未获取到机器人位姿")
    
    def delete_point(self):
        current_row = self.points_list.currentRow()
        if current_row >= 0 and current_row < len(self.points):
            self.points.pop(current_row)
            self.refresh_points_list()
            self.points_list.clearSelection() # 清除选中项
            self.update_map_display()
            self.selected_point_index = None  # 清除选中
        else:
            QMessageBox.warning(self, "警告", "请先选中要删除的点")
    
    def keyPressEvent(self, event):
        if event.isAutoRepeat():
            return
        
        key = event.key()
        if event.modifiers() & Qt.ControlModifier and key == Qt.Key_Z:
            self.undo_pgm_edit()
        elif key == Qt.Key_W or key == Qt.Key_Up:
            print("[cmd_vel]W")
            self.start_moving(0.2, 0.0)
        elif key == Qt.Key_S or key == Qt.Key_Down:
            print("[cmd_vel]S")
            self.start_moving(-0.2, 0.0)
        elif key == Qt.Key_A or key == Qt.Key_Left:
            print("[cmd_vel]A")
            self.start_moving(0.0, 0.3)
        elif key == Qt.Key_D or key == Qt.Key_Right:
            print("[cmd_vel]D")
            self.start_moving(0.0, -0.3)
        else:
            super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        if event.isAutoRepeat():
            return
            
        key = event.key()
        if key in [Qt.Key_W, Qt.Key_Up, Qt.Key_S, Qt.Key_Down, 
                   Qt.Key_A, Qt.Key_Left, Qt.Key_D, Qt.Key_Right]:
            self.stop_moving()
            print("[cmd_vel]stop")
        else:
            super().keyReleaseEvent(event)
    
    def closeEvent(self, event):
        """关闭窗口时清理ROS资源"""
        self._poll_executor.shutdown(wait=False, cancel_futures=True)
        try:
            if self.ros_client:
                self.ros_client.terminate()
        except:
            pass
        event.accept()

def main(args=None):
    app = QApplication(sys.argv)

    target_ip = None
    for arg in sys.argv[1:]:
        if not arg.startswith("-"):
            target_ip = arg
            print(f"[map_edit] 使用命令行 IP: {target_ip}")
            break

    editor = MapEditor(ip=target_ip)
    editor.show()
    sys.exit(app.exec_())


if __name__ == "__main__":
    main()
