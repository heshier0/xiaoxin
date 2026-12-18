"""管理独立的导航核心进程组，保持定位与最终安全出口在线。"""

import logging
import os
import signal
import subprocess
import threading
import time


logger = logging.getLogger(__name__)


def stop_process_group(process, deadline):
    # launch 已退出也要核对整个组，避免旧控制器与新控制器同时发布。
    for sig, grace in ((signal.SIGINT, 4.0), (signal.SIGTERM, 1.0), (signal.SIGKILL, 1.0)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            process.poll()
            return True
        until = min(deadline, time.monotonic() + grace)
        while time.monotonic() < until:
            process.poll()
            try:
                os.killpg(process.pid, 0)
            except ProcessLookupError:
                return True
            time.sleep(0.05)
        if time.monotonic() >= deadline:
            break
    logger.error('无法确认旧进程组已退出，不启动新进程 PID=%s', process.pid)
    return False


class NavigationProcess:
    def __init__(self):
        self._process = None
        self._lock = threading.Lock()
        self._closed = False

    def _start(self):
        command = ['ros2', 'launch']
        if os.environ.get('ROS_NODE_PREFIX'):
            command += ['--launch-prefix', os.environ['ROS_NODE_PREFIX']]
        command += ['slam_control', 'navigation.launch.py', 'launch_peripherals:=false']
        self._process = subprocess.Popen(command, start_new_session=True)
        logger.info('导航核心已启动，进程组 PID=%s', self._process.pid)

    def start(self):
        with self._lock:
            self._start()

    def _stop(self, deadline):
        process = self._process
        if process is None:
            return False
        if not stop_process_group(process, deadline):
            return False
        self._process = None
        return True

    def restart(self, deadline):
        with self._lock:
            if self._closed or deadline - time.monotonic() < 6.0:
                return False
            try:
                if not self._stop(deadline):
                    return False
                self._start()
            except OSError:
                logger.exception('重启导航核心失败')
                return False
            return True

    def close(self):
        with self._lock:
            self._closed = True
            self._stop(time.monotonic() + 7.0)
