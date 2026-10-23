"""导航录包模块：独立管理 rosbag 子进程，不依赖导航或 ROS Python 对象。"""

import atexit
import argparse
from dataclasses import dataclass
from datetime import datetime
import fcntl
import hashlib
import json
import logging
import os
from pathlib import Path
import queue
import shutil
import signal
import subprocess
import threading
import time
import uuid


NAVIGATION_TOPICS = (
    '/tf', '/tf_static', '/map', '/scan', '/foot_state',
    '/wheel_odom', '/wheel_odom/diagnostics', '/odom',
    '/imu/data_raw', '/imu/data_nav', '/amcl_pose', '/particle_cloud',
    '/cmd_vel_controller', '/cmd_vel_recovery', '/cmd_vel_alignment',
    '/cmd_vel_nav', '/cmd_vel_pre_collision', '/cmd_vel_collision', '/cmd_vel',
    '/local_costmap/costmap_raw', '/global_costmap/costmap_raw',
    '/controller_server/navigation_data_health',
    '/local_costmap/navigation_data_health', '/global_costmap/navigation_data_health',
    '/local_costmap/published_footprint', '/global_costmap/published_footprint',
    '/plan', '/task_goal', '/alarm_state', '/ultrasonic_ranges', '/battery_state', '/head_position',
    '/auto_dock/state', '/docking/marker_pose', '/docking/aruco_reprojection_error',
    '/docking/perception_status', '/docking_collision_bypass',
    '/depth_obstacles/points', '/depth_obstacle_filter/status',
    '/bypass_events', '/parameter_events', '/diagnostics',
)
RAW_DEPTH_TOPICS = (
    '/camera_lower/camera_lower/depth/color/points',
    '/camera_lower/camera_lower/depth/points', '/camera_lower/camera_lower/points',
)
OWNER = 'xiaoxin-nav-bag-v1'


@dataclass(frozen=True)
class RecorderConfig:
    """容量按字节计算；只清理带本模块标识的已关闭录制目录。"""

    enabled: bool = True
    tail_seconds: float = 300.0
    split_seconds: int = 60
    split_bytes: int = 100_000_000
    max_bytes: int = 6_000_000_000
    min_free_bytes: int = 2_000_000_000
    ready_timeout: float = 8.0

    @classmethod
    def from_env(cls):
        def number(name, default, cast=float):
            value = cast(os.environ.get(name, default))
            if value <= 0:
                raise ValueError(f'{name} 必须大于零')
            return value

        return cls(
            enabled=os.environ.get('ROBOT_NAV_BAG_ENABLED', 'true').lower()
            in ('1', 'true', 'yes', 'on'),
            tail_seconds=number('ROBOT_NAV_BAG_TAIL_SEC', 300),
            split_seconds=number('ROBOT_NAV_BAG_SPLIT_SEC', 60, int),
            split_bytes=number('ROBOT_NAV_BAG_SPLIT_BYTES', 100_000_000, int),
            max_bytes=number('ROBOT_NAV_BAG_MAX_BYTES', 6_000_000_000, int),
            min_free_bytes=number('ROBOT_NAV_BAG_MIN_FREE_BYTES', 2_000_000_000, int),
            ready_timeout=number('ROBOT_NAV_BAG_READY_TIMEOUT_SEC', 8),
        )


def write_json(path, value):
    """原子写入清理所依赖的录制清单，避免中途退出留下半份 JSON。"""
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')
    temporary.replace(path)


def directory_size(path):
    total = 0
    for entry in path.rglob('*'):
        try:
            if entry.is_file() and not entry.is_symlink():
                total += entry.stat().st_size
        except FileNotFoundError:
            # 分卷压缩会在统计期间替换文件。
            continue
    return total


class BagRecorder:
    """正常轮次按充电接触收尾；异常与充电确认超时保留诊断数据。"""

    def __init__(self, directory, config=None, raw_depth=False, logger=None):
        self.directory = Path(directory)
        self.logger = logger or logging.getLogger(__name__)
        self.last_error = None
        try:
            self.config = config or RecorderConfig.from_env()
        except (TypeError, ValueError) as error:
            self.config = RecorderConfig(enabled=False)
            self.last_error = f'录包配置无效，已禁用录制：{error}'
            self.logger.error(self.last_error)
        self.topics = list(NAVIGATION_TOPICS) + (list(RAW_DEPTH_TOPICS) if raw_depth else [])
        self._lock = threading.RLock()
        self._process = None
        self._session = None
        self._manifest = None
        self._stop_at = None
        self._subscribed = set()
        self._subscription_changed = threading.Event()
        self._closed = threading.Event()
        self._monitor = None
        self._directory_lock = None
        self._emergency_pressed = False
        self._signals = queue.SimpleQueue()
        self._signal_lock = threading.Lock()
        self._last_signals = {'charge': None, 'emergency': False}
        self._round_started = None
        self._departed = False
        self._charge_contact = None
        self._home_succeeded = False
        atexit.register(self.close)

    def _command(self, output, qos, topics):
        return [
            'ros2', 'bag', 'record', '-o', str(output),
            # 实机 Zstd 文件压缩出现跨分卷流；原生 SQLite 分卷可独立读取。
            '--storage', 'sqlite3', '--max-cache-size', '20000000',
            '--max-bag-duration', str(self.config.split_seconds),
            '--max-bag-size', str(self.config.split_bytes),
            '--qos-profile-overrides-path', str(qos), *topics,
        ]

    def _event(self, name, context=None):
        if self._session is None:
            return
        entry = {'time': time.time(), 'event': name, 'context': context or {}}
        try:
            with (self._session / 'events.jsonl').open('a', encoding='utf-8') as stream:
                stream.write(json.dumps(entry, ensure_ascii=False) + '\n')
        except OSError as error:
            self.logger.error('写入录包事件失败：%s', error)

    def _save(self):
        write_json(self._session / 'recording.json', self._manifest)

    def _sessions(self):
        if not self.directory.exists():
            return []
        sessions = []
        for path in self.directory.glob('navbag_*'):
            if path.is_symlink() or not path.is_dir():
                continue
            try:
                manifest = json.loads((path / 'recording.json').read_text(encoding='utf-8'))
                if isinstance(manifest, dict) and manifest.get('owner') == OWNER:
                    datetime.fromtimestamp(manifest['started_at'])
                    sessions.append((path, manifest))
            except (OSError, ValueError, KeyError, TypeError, OverflowError):
                continue
        return sessions

    def _recover_abandoned_sessions(self):
        for path, manifest in self._sessions():
            if manifest.get('state') != 'active':
                continue
            try:
                args = Path(f'/proc/{manifest["pid"]}/cmdline').read_bytes().split(b'\0')
                alive = str(path / 'bag').encode() in args
            except (OSError, KeyError):
                alive = False
            if not alive:
                manifest.update(state='interrupted', failed=True, ended_at=time.time())
                write_json(path / 'recording.json', manifest)
            else:
                raise RuntimeError(f'已有录包进程仍在写入 {path}，不重复录制')

    def _prune(self):
        sessions = self._sessions()
        today = datetime.fromtimestamp(time.time()).date()
        total = sum(directory_size(p) for p, _ in sessions)
        candidates = [(p, m) for p, m in sessions
                      if m.get('state') in ('closed', 'interrupted') and p != self._session]
        # 容量不足时先删成功任务，再删失败任务；活动目录和未知目录永不删除。
        candidates.sort(key=lambda item: (
            bool(item[1].get('failed')), item[1].get('started_at', 0)))
        for path, manifest in candidates:
            expired = datetime.fromtimestamp(manifest['started_at']).date() < today
            low_disk = shutil.disk_usage(self.directory).free < self.config.min_free_bytes
            if not expired and total < self.config.max_bytes and not low_disk:
                continue
            size = directory_size(path)
            self.logger.info('清理已关闭的录包目录：%s', path)
            try:
                shutil.rmtree(path)
            except FileNotFoundError:
                # 日志管理可能已在同一时刻清理了该目录。
                pass
            total -= size
        return (total < self.config.max_bytes
                and shutil.disk_usage(self.directory).free >= self.config.min_free_bytes)

    def start(self, label='navigation', context=None, topics=None):
        if not self.config.enabled or self._closed.is_set():
            return None
        try:
            with self._lock:
                self._drain_signals()
                if self._process is not None and self._process.poll() is not None:
                    self._finish('recorder_exited', failed=True)
                if self._process is None:
                    self.directory.mkdir(parents=True, exist_ok=True)
                    self._directory_lock = (self.directory / 'recorder.lock').open('a')
                    fcntl.flock(self._directory_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    self._recover_abandoned_sessions()
                    if not self._prune():
                        self.last_error = '磁盘空间或录包配额不足，未启动录制'
                        self.logger.error(self.last_error)
                        self._finish('storage_limit')
                        return None
                    session = self.directory / (
                        f'navbag_{time.strftime("%Y%m%d_%H%M%S")}_{uuid.uuid4().hex[:8]}')
                    session.mkdir()
                    qos = session / 'qos_overrides.yaml'
                    # JSON 也是合法 YAML；静态地图和静态 TF 必须补取已发布的样本。
                    overrides = {name: {
                        'durability': 'transient_local', 'reliability': 'reliable',
                        'history': 'keep_last', 'depth': 100,
                    } for name in ('/map', '/tf_static')}
                    selected = list(dict.fromkeys(self.topics + list(topics or [])))
                    overrides.update({name: {
                        'durability': 'volatile', 'reliability': 'best_effort',
                        'history': 'keep_last', 'depth': 100,
                    } for name in selected if name.startswith('/cmd_vel')})
                    write_json(qos, overrides)
                    self._session = session
                    self._manifest = {
                        'owner': OWNER, 'state': 'active', 'started_at': time.time(),
                        'failed': False, 'topics': selected, 'pid': None,
                        'environment': {k: os.environ.get(k) for k in (
                            'ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION', 'ROBOT_USE_DEPTH_OBSTACLES')},
                    }
                    self._save()
                    self._subscribed = set()
                    self._subscription_changed.clear()
                    self._process = subprocess.Popen(
                        self._command(session / 'bag', qos, selected),
                        stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                        text=True, start_new_session=True)
                    self._manifest['pid'] = self._process.pid
                    self._save()
                    self._round_started = time.monotonic()
                    self._departed = False
                    self._charge_contact = None
                    threading.Thread(target=self._read_output,
                                     args=(self._process, session), daemon=True).start()
                    threading.Thread(target=self._snapshot,
                                     args=(session,), daemon=True).start()
                    self.logger.info('导航录包已启动：%s', session)
                    self.last_error = None
                    if self._monitor is None:
                        self._monitor = threading.Thread(target=self._watch, daemon=True)
                        self._monitor.start()
                self._stop_at = None
                self._home_succeeded = False
                self._event('start', {'label': label, **(context or {})})
                path = str(self._session / 'bag')
                process = self._process
            self._wait_ready(process)
            return path
        except Exception as error:
            self.last_error = str(error)
            self.logger.exception('启动导航录包失败；不阻止导航：%s', error)
            with self._lock:
                if self._session is not None:
                    self._finish('start_failed', failed=True)
                elif self._directory_lock is not None:
                    self._directory_lock.close()
                    self._directory_lock = None
            return None

    def _read_output(self, process, session):
        log = None
        try:
            log = (session / 'recorder.log').open('a', encoding='utf-8')
            for line in process.stdout:
                if log is not None:
                    try:
                        log.write(line)
                        log.flush()
                    except OSError as error:
                        self.logger.error('录包日志写入失败：%s', error)
                        log.close()
                        log = None
                if process is self._process and "Subscribed to topic '" in line:
                    topic = line.split("Subscribed to topic '", 1)[1].split("'", 1)[0]
                    self._subscribed.add(topic)
                    self._subscription_changed.set()
                if any(word in line.lower() for word in ('error', 'dropped', 'lost messages')):
                    self.logger.warning('录包进程：%s', line.rstrip())
        except OSError:
            self.logger.exception('录包输出读取失败')
        finally:
            if log is not None:
                log.close()
            process.stdout.close()

    def _wait_ready(self, process):
        required = {'/scan', '/odom', '/tf', '/foot_state', '/wheel_odom'}
        deadline = time.monotonic() + self.config.ready_timeout
        while process.poll() is None and time.monotonic() < deadline:
            if required.issubset(self._subscribed):
                return
            self._subscription_changed.wait(timeout=min(.1, self.config.ready_timeout))
            self._subscription_changed.clear()
        missing = sorted(required - self._subscribed)
        self.last_error = f'录包订阅未就绪：{missing}'
        self.logger.error('%s；不阻止导航，请检查 recorder.log', self.last_error)

    def result(self, status, context=None):
        with self._lock:
            if self._process is None:
                return
            self._manifest['failed'] |= status in ('FAILED', 'CANCELED', 'INTERRUPTED', 'EMERGENCY_STOP')
            if (context or {}).get('task_kind') == 'RETURN_HOME':
                self._home_succeeded = status == 'SUCCEEDED'
            self._event('result', {**(context or {}), 'status': status})
            try:
                self._save()
            except OSError:
                self.logger.exception('保存录包结果失败')

    def stop(self, context=None):
        """普通到点等待返航接触，异常进入尾录；新任务会取消超时期限。"""
        with self._lock:
            if self._process is not None and self._stop_at is None:
                self._stop_at = time.monotonic() + self.config.tail_seconds
                event = 'tail' if self._manifest['failed'] else 'awaiting_charge'
                self._event(event, context)
                self.logger.info('导航录包等待充电接触或异常尾录到期（%.0f 秒）：%s',
                                 self.config.tail_seconds, self._session)

    def _queue_signal(self, name, value):
        # ROS 回调只入队，不等待录包关闭或文件压缩持有的生命周期锁。
        with self._signal_lock:
            if self._last_signals[name] != value:
                self._last_signals[name] = value
                self._signals.put((name, value, time.monotonic()))

    def charge(self, active):
        """传入真实充电接触信号，不使用缓存的机器人状态代替。"""
        self._queue_signal('charge', bool(active))

    def emergency(self, pressed):
        """传入硬件急停状态；按下沿由后台处理，持续上报不延长尾录。"""
        self._queue_signal('emergency', bool(pressed))

    def _drain_signals(self):
        while not self._signals.empty():
            name, value, received = self._signals.get_nowait()
            if name == 'emergency':
                if value and not self._emergency_pressed and self._process is not None:
                    self.result('EMERGENCY_STOP')
                    self._stop_at = received + self.config.tail_seconds
                    self._event('hardware_emergency_stop')
                self._emergency_pressed = value
            elif self._process is not None and received >= self._round_started:
                if not value:
                    if not self._departed:
                        self._event('dock_departed')
                    self._departed = True
                    self._charge_contact = None
                elif self._charge_contact is None:
                    self._charge_contact = received
                    self._event('dock_contact')

    def _finish(self, reason, failed=False):
        process = self._process
        if process is not None and process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGINT)
                process.wait(timeout=30)
            except (OSError, subprocess.TimeoutExpired):
                self.logger.error('录包进程未正常退出，保留未完成文件：%s', self._session)
                failed = True
                if process.poll() is None:
                    try:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait(timeout=5)
                    except (OSError, subprocess.TimeoutExpired):
                        self.logger.exception('无法终止录包进程')
        if self._session is not None:
            self._event('closed', {'reason': reason})
            self._manifest.update(
                state='active' if process is not None and process.poll() is None else 'closed',
                ended_at=time.time(), reason=reason,
                failed=bool(failed or self._manifest['failed']))
            try:
                self._save()
            except OSError:
                self.logger.exception('保存录包关闭状态失败')
        self._process = None
        self._session = None
        self._manifest = None
        self._stop_at = None
        self._round_started = None
        self._departed = False
        self._charge_contact = None
        self._home_succeeded = False
        if self._directory_lock is not None:
            self._directory_lock.close()
            self._directory_lock = None

    def _tick(self):
        with self._lock:
            self._drain_signals()
            if self._process is None:
                if self.directory.exists():
                    self._prune()
                return
            if self._process.poll() is not None:
                self.last_error = '录包进程提前退出'
                self.logger.error('%s：%s', self.last_error, self._session)
                self._finish('recorder_exited', failed=True)
            elif not self._prune():
                self.last_error = '录包达到配额或磁盘空间不足，停止录制，不影响导航'
                self.logger.error(self.last_error)
                self._finish('storage_limit', failed=True)
            elif (not self._manifest['failed'] and self._home_succeeded
                  and self._charge_contact is not None):
                self._finish('charge_contact')
            elif self._stop_at is not None and time.monotonic() >= self._stop_at:
                if self._manifest['failed']:
                    self._finish('tail_complete')
                else:
                    self.logger.warning('未确认本轮离桩后的返航充电接触，按超时结束录包：%s', self._session)
                    self._finish('charge_contact_timeout', failed=True)

    def _watch(self):
        while not self._closed.wait(2):
            try:
                self._tick()
            except Exception:
                self.logger.exception('录包维护失败')

    def close(self):
        self._closed.set()
        with self._lock:
            self._finish('shutdown')

    def _snapshot(self, session):
        """后台保存实际运行参数和安装配置，不阻塞导航准备。"""
        try:
            destination = session / 'config'
            destination.mkdir()
            for target in ('/global_costmap/global_costmap', '/local_costmap/local_costmap',
                           '/planner_server', '/controller_server', '/bt_navigator',
                           '/x10/lslidar_driver_node', '/ekf_filter_node', '/map_server',
                           '/auto_docking_node', '/aruco_detector'):
                path = destination / (target.strip('/').replace('/', '_') + '.yaml')
                try:
                    result = subprocess.run(['ros2', 'param', 'dump', target],
                                            capture_output=True, text=True, timeout=8)
                    content = result.stdout if result.returncode == 0 else (
                        f'参数查询失败，退出码 {result.returncode}\n' + result.stdout + result.stderr)
                    path.write_text(content, encoding='utf-8')
                except subprocess.TimeoutExpired:
                    path.write_text('参数查询超时\n', encoding='utf-8')
            for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep):
                if not prefix:
                    continue
                share = Path(prefix) / 'share/slam_control'
                if share.is_dir():
                    docking = share / 'config/docking.yaml'
                    if docking.is_file():
                        shutil.copy2(docking, destination / 'docking.yaml')
                    for relative in ('params', 'behavior_trees'):
                        source = share / relative
                        if source.is_dir():
                            shutil.copytree(source, destination / relative, dirs_exist_ok=True)
                    break
            hashes = {str(p.relative_to(destination)): hashlib.sha256(p.read_bytes()).hexdigest()
                      for p in destination.rglob('*') if p.is_file()}
            write_json(destination / 'sha256.json', hashes)
        except Exception as error:
            self.logger.warning('录包配置快照未完整保存：%s', error)


def main():
    parser = argparse.ArgumentParser(description='独立录制导航诊断 bag，Ctrl+C 正常收尾')
    parser.add_argument('--directory', default=os.environ.get(
        'ROBOT_BAG_DIR', os.environ.get('ROBOT_LOG_DIR', '/home/user/robot_log')))
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO)
    recorder = BagRecorder(args.directory, raw_depth=os.environ.get(
        'ROBOT_RECORD_RAW_DEPTH_POINTS', 'false').lower() in ('1', 'true', 'yes', 'on'))
    stopped = threading.Event()
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, lambda *_: stopped.set())
    try:
        if recorder.start('standalone') is None:
            return 1
        stopped.wait()
    finally:
        recorder.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
