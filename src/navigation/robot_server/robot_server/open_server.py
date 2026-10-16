#OPEN_SERVER.PY

import argparse
import atexit
import fcntl
import os
import signal
import sys

from rclpy.utilities import remove_ros_args

from slam_control.site_paths import default_map_prefix

from robot_server.http_server_v2 import NavigationServerV2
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
        help='启用服务调试模式；录包默认开启，由 ROBOT_NAV_BAG_ENABLED 控制'
    )
    
    args = parser.parse_args(remove_ros_args(args=sys.argv)[1:])
    navigation_manager = SlamProcessManager(default_map_prefix())
    print("server port:", args.port)
    server = NavigationServerV2(
        host='0.0.0.0',
        port=args.port,
        debug=args.debug)
    server.set_nav_handle(navigation_manager)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    try:
        server.start(use_thread=False)
    finally:
        server._bag_recorder.close()
        navigation_manager.carto.stop()

if __name__ == "__main__":
    main()
