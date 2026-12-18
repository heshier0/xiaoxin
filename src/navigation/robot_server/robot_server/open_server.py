#OPEN_SERVER.PY

import argparse
import atexit
import fcntl
import os
import signal
import sys
import threading

from rclpy.utilities import remove_ros_args

from slam_control.site_paths import default_map_prefix

from robot_server.http_server import NavigationServer
from robot_server.navigation_process import NavigationProcess
from robot_server.slam_process_manager import SlamProcessManager


LOCK_PATH = "/tmp/robot_open_server.lock"


def _acquire_singleton_lock():
    lock_file = open(LOCK_PATH, "w", encoding="utf-8")
    try:
        fcntl.flock(lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print(f"open_server is already running (lock: {LOCK_PATH})")
        sys.exit(1)
    lock_file.write(str(os.getpid()))
    lock_file.flush()

    def _cleanup():
        try:
            fcntl.flock(lock_file, fcntl.LOCK_UN)
        finally:
            lock_file.close()

    atexit.register(_cleanup)
    return lock_file


def main():
    _acquire_singleton_lock()
    
    parser = argparse.ArgumentParser(description="啟動機器人導航服務器")
    # 添加 port 參數，設置默認值為 2444，類型為整數
    parser.add_argument(
        '--port', 
        type=int, 
        default=2333, 
        help='指定服務器運行的端口 (預設: 2333)'
    )
    parser.add_argument(
        '--debug',
        action='store_true',
        help='启用服务调试模式；导航录包由 ROBOT_NAV_BAG_ENABLED 显式开启'
    )
    
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    navigation_manager = SlamProcessManager(default_map_prefix())
    print("server port:", args.port)
    server = NavigationServer(
        host='0.0.0.0',
        port=args.port,
        debug=args.debug)

    def _stop_server(*_args):
        raise SystemExit(1 if server._executor_failed.is_set() else 0)

    signal.signal(signal.SIGTERM, _stop_server)
    signal.signal(signal.SIGINT, _stop_server)
    server._executor_failure_callback = (
        lambda: os.kill(os.getpid(), signal.SIGTERM))
    server.set_nav_handle(navigation_manager)
    core = NavigationProcess() if os.environ.get('ROBOT_MANAGED_NAV_CORE') == 'true' else None
    server.navigation_core = core
    try:
        if core is not None:
            core.start()
            threading.Thread(target=server.task_manager.monitor_idle_navigation_core,
                             name='IdleNav2Monitor', daemon=True).start()
        server.start(use_thread=False)
    finally:
        server._shutdown_requested.set()
        if core is not None:
            core.close()
        server._bag_recorder.close()
        with server._relocalization_transaction_lock:
            navigation_manager.carto.stop()
        server.shutdown()

if __name__ == "__main__":
    main()
