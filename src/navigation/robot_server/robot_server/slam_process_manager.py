# SLAM_PROCESS_MANAGER.PY

import subprocess
import signal
import time
import os
import logging
import threading
import sys

# --- 配置与日志 ---
logging.basicConfig(
    level=logging.INFO,
    format='[%(asctime)s] [%(levelname)s] [%(threadName)s] %(message)s',
    datefmt='%Y-%m-%d %H:%M:%S',
    force=True
)
logger = logging.getLogger("SlamProcessManager")



import rclpy
from rclpy.node import Node
from launch_ros.substitutions import FindPackageShare
from rclpy.executors import SingleThreadedExecutor

from slam_control.site_paths import default_map_prefix

from robot_server.navigation_process import stop_process_group
from robot_server.robot_navigator import BasicNavigator, TaskResult


# 1. 定义要运行的 ROS 2 launch 命令
# ros2 launch slam_control navigation.launch.py map_filename:=maps/myfloor3 sim:=true
Navigation_COMMAND = [
    'ros2',
    'launch',
    'slam_control',
    'navigation.launch.py',
    f'map_filename:={default_map_prefix()}',
    'sim:=false'
]
# ros2 launch slam_control mapping.launch.py
Mapping_COMMAND = [
    'ros2', 
    'launch', 
    'slam_control', 
    'imu_mapping.launch.py', 
]

Localization_Command = [
    'ros2',
    'launch',
    'slam_control',
    'amcl_localization.launch.py',
    f'map_filename:={default_map_prefix()}.yaml',
    'use_sim_time:=false',
]

Update_COMMAND = [
    'ros2',
    'launch',
    'slam_control',
    'update_mapping.launch.py',
    f'map_filename:={default_map_prefix()}',
    'sim:=false'
]

WRITE_STATE_SERVICE_WAIT_SEC = 5.0
WRITE_STATE_RESPONSE_WAIT_SEC = 10.0


class SlamProcessManager:
    def __init__(self, file_path):
        rclpy.init()
        self.node = Node('slam_process_manager')
        self.carto = SimpleCartographerStarter()
        self.current_map_file = None
        self._mode_lock = threading.RLock()
        self._mode_state = 'LOCALIZATION_STARTING'
        self._mode_error = ''
        self._mode_updated_at = time.time()
        self._mapping_worker = None
        self.change_map(file_path)
    
    def __del__(self):
        self.carto.stop()
        
    
    def change_map(self, file_name):
        '''无后缀'''
        file_name = os.path.splitext(file_name)[0]
        self.current_map_file = file_name
        with self._mode_lock:
            self._mode_state = 'LOCALIZATION_STARTING'
            self._mode_error = ''
            self._mode_updated_at = time.time()
        self.carto.start_loc(file_name)
        with self._mode_lock:
            self._mode_state = 'LOCALIZATION'
            self._mode_updated_at = time.time()
        return 1

    def restart_localization(self):
        """只重建当前定位组，不清理其他进程或切换地图。"""
        with self._mode_lock:
            if (self._mode_state != 'LOCALIZATION' or not self.current_map_file
                    or self.carto.mode != 'loc' or self.carto.process is None):
                return False
            if not stop_process_group(self.carto.process, time.monotonic() + 7.0):
                return False
            self.carto.process = None
            self.carto._launch('loc', self.current_map_file)
            self._mode_updated_at = time.time()
            return True

    def switch_localization_config(self, configuration_basename):
        if not self.current_map_file:
            logger.error("Cannot switch localization config: current_map_file is empty")
            return False
        with self._mode_lock:
            self._mode_state = 'LOCALIZATION_STARTING'
            self._mode_error = ''
            self._mode_updated_at = time.time()
        self.carto.start_loc(self.current_map_file, configuration_basename=configuration_basename)
        with self._mode_lock:
            self._mode_state = 'LOCALIZATION'
            self._mode_updated_at = time.time()
        return True



    def start_mapping_launch(self):
        """Backward-compatible synchronous entry point."""
        return self.carto.start_mapping()

    def request_start_mapping(self):
        """Start fresh mapping asynchronously and idempotently.

        HTTP callers must never block while Cartographer tears down the
        localization process and waits for the first mapping node. Repeated
        requests during the transition return the current state instead of
        restarting Cartographer again.
        """
        with self._mode_lock:
            if self._mode_state in (
                    'MAPPING_STARTING', 'MAPPING_WAIT_FIRST_NODE', 'MAPPING'):
                return {
                    'accepted': True,
                    'already_in_progress': True,
                    'state': self._mode_state,
                    'error': self._mode_error,
                }
            self._mode_state = 'MAPPING_STARTING'
            self._mode_error = ''
            self._mode_updated_at = time.time()
            self._mapping_worker = threading.Thread(
                target=self._mapping_start_worker,
                name='MappingStartWorker',
                daemon=True,
            )
            self._mapping_worker.start()
            return {
                'accepted': True,
                'already_in_progress': False,
                'state': self._mode_state,
                'error': '',
            }

    def _mapping_start_worker(self):
        try:
            self.carto.start_mapping()
            with self._mode_lock:
                self._mode_state = 'MAPPING_WAIT_FIRST_NODE'
                self._mode_updated_at = time.time()
            ready, reason = self.carto.wait_for_first_mapping_node(timeout_sec=20.0)
            with self._mode_lock:
                if ready:
                    self._mode_state = 'MAPPING'
                    self._mode_error = ''
                else:
                    self._mode_state = 'MAPPING_ERROR'
                    self._mode_error = reason
                self._mode_updated_at = time.time()
        except Exception as error:
            logger.exception('Fresh mapping startup failed: %s', error)
            with self._mode_lock:
                self._mode_state = 'MAPPING_ERROR'
                self._mode_error = str(error)
                self._mode_updated_at = time.time()

    def get_slam_state(self):
        with self._mode_lock:
            return {
                'state': self._mode_state,
                'error': self._mode_error,
                'updated_at': self._mode_updated_at,
                'process_alive': self.carto.is_alive(),
                'mode': self.carto.mode,
            }

    def start_update_mapping_launch(self, file_name):
        '''无后缀'''
        # 去掉文件扩展名
        file_name = os.path.splitext(file_name)[0]
        self.current_map_file = file_name
        self.carto.start_update(file_name)

    def get_current_map_file(self):
        return self.current_map_file

    def stop_mapping_launch(self):
        self.carto.stop()

    def _call_write_state_service(self, future):
        """Wait for one write_state response and return a local result."""
        temp_executor = SingleThreadedExecutor()
        try:
            temp_executor.add_node(self.node)
            rclpy.spin_until_future_complete(
                self.node,
                future,
                executor=temp_executor,
                timeout_sec=WRITE_STATE_RESPONSE_WAIT_SEC,
            )
            if not future.done():
                message = (
                    "Cartographer /write_state did not respond within "
                    f"{WRITE_STATE_RESPONSE_WAIT_SEC:.0f} seconds.")
                self.node.get_logger().error(message)
                return {
                    'code': -1,
                    'error_code': 'map_save_timeout',
                    'message': message,
                }

            try:
                response = future.result()
            except Exception as error:
                message = f"Cartographer /write_state call failed: {error}"
                self.node.get_logger().error(message)
                return {
                    'code': -3,
                    'error_code': 'map_save_failed',
                    'message': message,
                }

            status = getattr(response, 'status', None)
            if status is None:
                message = "Cartographer /write_state returned no status."
                self.node.get_logger().error(message)
                return {
                    'code': -3,
                    'error_code': 'map_save_failed',
                    'message': message,
                }

            code = int(getattr(status, 'code', -3))
            status_message = str(getattr(status, 'message', '') or '')
            if code == 0:
                message = status_message or "Cartographer state saved."
                self.node.get_logger().info(message)
                return {'code': 0, 'message': message}

            message = status_message or (
                f"Cartographer /write_state returned status code {code}.")
            self.node.get_logger().error(
                f"Cartographer state save failed: code={code}, "
                f"message={message}")
            return {
                'code': code,
                'error_code': 'map_save_failed',
                'message': message,
            }
        except Exception as error:
            message = f"Cartographer /write_state wait failed: {error}"
            self.node.get_logger().error(message)
            return {
                'code': -3,
                'error_code': 'map_save_failed',
                'message': message,
            }
        finally:
            try:
                temp_executor.remove_node(self.node)
            except Exception:
                pass

    def save_pbstream_and_pgm(self, file_path):
        client = None
        try:
            from cartographer_ros_msgs.srv import WriteState
            client = self.node.create_client(WriteState, '/write_state')
            if not client.wait_for_service(
                    timeout_sec=WRITE_STATE_SERVICE_WAIT_SEC):
                message = (
                    "Cartographer /write_state service was not available "
                    f"within {WRITE_STATE_SERVICE_WAIT_SEC:.0f} seconds.")
                self.node.get_logger().error(message)
                return {
                    'code': -2,
                    'error_code': 'map_save_service_unavailable',
                    'message': message,
                }

            request = WriteState.Request()
            request.filename = os.path.join(file_path) + ".pbstream"
            logger.info(f"try saving pbstream to: {request.filename}")
            future = client.call_async(request)
            return self._call_write_state_service(future)
        except Exception as error:
            message = f"Unable to call Cartographer /write_state: {error}"
            self.node.get_logger().error(message)
            return {
                'code': -3,
                'error_code': 'map_save_failed',
                'message': message,
            }
        finally:
            if client is not None:
                try:
                    self.node.destroy_client(client)
                except Exception:
                    pass
        


class SimpleCartographerStarter:
    def __init__(self):
        self.process = None
        self.mode = None
        self._first_node_seen = threading.Event()
        self._mapping_failed = threading.Event()
        self._output_thread = None
        self._stale_patterns = {
            'loc': [
                '/opt/ros/humble/bin/ros2 launch .*slam_control amcl_localization.launch.py',
                '/opt/ros/humble/bin/ros2 launch .*slam_control localization.launch.py',
                'nav2_amcl amcl',
                '__node:=amcl',
                '__node:=map_server',
                '__node:=lifecycle_manager_localization',
                # Kill an orphaned pre-v2 Cartographer localization process so
                # it cannot publish a second map->odom transform beside AMCL.
                'cartographer_ros cartographer_node',
            ],
            'mapping': [
                '/opt/ros/humble/bin/ros2 launch .*slam_control imu_mapping.launch.py',
                'cartographer_ros cartographer_node',
                # Mapping and AMCL are mutually exclusive in v2. These also
                # clean stale processes left by a hard service restart.
                'nav2_amcl amcl',
                '__node:=amcl',
                '__node:=map_server',
                '__node:=lifecycle_manager_localization',
            ],
            'update': [
                '/opt/ros/humble/bin/ros2 launch .*slam_control update_mapping.launch.py',
                'cartographer_ros cartographer_node',
                'nav2_amcl amcl',
                '__node:=amcl',
                '__node:=map_server',
                '__node:=lifecycle_manager_localization',
            ],
        }
    def __del__(self):
        self.stop()
    
    def start_loc(self, map_file, configuration_basename=None) :
        self._start('loc', map_file, configuration_basename=configuration_basename)

    def start_mapping(self) :
        self._start('mapping')

    def start_update(self, map_file):
        self._start('update', map_file)

    def _cleanup_stale_processes(self, mode):
        patterns = self._stale_patterns.get(mode, [])
        for pattern in patterns:
            try:
                subprocess.run(['pkill', '-f', pattern], check=False)
            except Exception as e:
                logger.warning(f"清理旧进程失败 pattern={pattern}: {e}")
        if patterns:
            time.sleep(1.0)

    def _start(self, mode, map_file=None, configuration_basename=None):
        if self.process != None:
            logger.info("Stopping previous localization/mapping process")
            self.stop()

        self._cleanup_stale_processes(mode)
        return self._launch(mode, map_file, configuration_basename)

    def _launch(self, mode, map_file, configuration_basename=None):

        cmd = self._build_command(mode, map_file, configuration_basename=configuration_basename)
        logger.info(f"启动: {' '.join(cmd)}")
        
        self._first_node_seen = threading.Event()
        self._mapping_failed = threading.Event()
        self.mode = mode
        self.process = subprocess.Popen(
            cmd, start_new_session=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
        )
        self._output_thread = threading.Thread(
            target=self._forward_output,
            args=(self.process.stdout, self._first_node_seen, self._mapping_failed),
            daemon=True,
        )
        self._output_thread.start()
        return self.process
    
    def is_alive(self):
        return self.process is not None and self.process.poll() is None

    @staticmethod
    def _forward_output(stream, ready, failed):
        try:
            for line in stream:
                if b'Adding submap to PoseGraph' in line:
                    ready.set()
                if b'Check failed:' in line or b'FATAL' in line:
                    failed.set()
                sys.stdout.buffer.write(line)
                sys.stdout.buffer.flush()
        finally:
            stream.close()

    def wait_for_first_mapping_node(self, timeout_sec=20.0):
        """等待建图进程输出首个 PoseGraph 节点。"""
        deadline = time.monotonic() + max(1.0, float(timeout_sec))
        while time.monotonic() < deadline:
            if self._first_node_seen.is_set():
                logger.info('Fresh mapping first PoseGraph node is ready.')
                return True, 'first_pose_graph_node_ready'
            if self._mapping_failed.is_set():
                return False, 'cartographer_fatal_before_first_node'
            if not self.is_alive():
                if self._output_thread:
                    self._output_thread.join(timeout=0.2)
                if self._first_node_seen.is_set():
                    return True, 'first_pose_graph_node_ready'
                return False, 'cartographer_process_exited_before_first_node'
            time.sleep(0.2)
        return False, 'mapping_first_node_timeout'

    def _build_command(self, mode, map_file, configuration_basename=None):
        # 使用副本以避免修改全局列表
        if mode == 'update' and map_file is not None:
            cmd = list(Update_COMMAND)
            cmd[4] = f'map_filename:={map_file}'
        if mode == 'mapping':
            cmd = list(Mapping_COMMAND)  
        if mode == 'loc' and map_file is not None:
            cmd = list(Localization_Command)
            cmd[4] = f'map_filename:={map_file}.yaml'
            # Navigation localization is AMCL in v2. The legacy
            # Cartographer configuration_basename argument is intentionally
            # ignored so old callers remain API-compatible without changing
            # the localization backend.
            # start_robot_service / xiaoxin.service 已启动 wheel_odometry_ekf，避免第二套 EKF+/wheel_odom
            cmd.append('launch_wheel_odometry_ekf:=false')
        if os.environ.get("ROS_NODE_PREFIX"):
            cmd[2:2] = ["--launch-prefix", os.environ["ROS_NODE_PREFIX"]]
        return cmd
    
    def stop(self):
        if self.process:
            try:
                if self.process.poll() is None:
                    pid = self.process.pid
                    pgid = os.getpgid(pid)
                    os.killpg(pgid, signal.SIGINT)
                    self.process.wait(timeout=10.0)
            except ProcessLookupError:
                pass
            except subprocess.TimeoutExpired:
                logger.warning('Localization/mapping process did not stop on SIGINT; terminating process group.')
                try:
                    os.killpg(os.getpgid(self.process.pid), signal.SIGTERM)
                except ProcessLookupError:
                    pass
                self.process.wait(timeout=5.0)
            finally:
                self.process = None
                self.mode = None
                if self._output_thread:
                    self._output_thread.join(timeout=1.0)
                    self._output_thread = None
            time.sleep(1)


if __name__ == '__main__':
    manager = SlamProcessManager()
