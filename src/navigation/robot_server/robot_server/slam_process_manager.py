# SLAM_PROCESS_MANAGER.PY

import subprocess
import signal
import time
import os
import logging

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

from slam_control.site_paths import default_cartographer_map_prefix, log_dir as site_log_dir

from robot_server.robot_navigator import BasicNavigator, TaskResult


# 1. 定义要运行的 ROS 2 launch 命令
# ros2 launch slam_control navigation.launch.py map_filename:=maps/myfloor3 sim:=true
Navigation_COMMAND = [
    'ros2',
    'launch',
    'slam_control',
    'navigation.launch.py',
    f'map_filename:={default_cartographer_map_prefix()}',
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
    'localization.launch.py',
    f'map_filename:={default_cartographer_map_prefix()}',
    'sim:=false',
    f'configuration_basename:={os.environ.get("ROBOT_STARTUP_LOCALIZATION_CONFIG", "m10p_2d_localization.lua")}'
]

Update_COMMAND = [
    'ros2',
    'launch',
    'slam_control',
    'update_mapping.launch.py',
    f'map_filename:={default_cartographer_map_prefix()}',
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
        self.change_map(file_path)
    
    def __del__(self):
        self.carto.stop()
        
    
    def change_map(self, file_name):
        '''无后缀'''
        # 去掉文件扩展名
        file_name = os.path.splitext(file_name)[0]
        self.current_map_file = file_name
        self.carto.start_loc(file_name)
        return 1

    def switch_localization_config(self, configuration_basename):
        if not self.current_map_file:
            logger.error("Cannot switch localization config: current_map_file is empty")
            return False
        self.carto.start_loc(self.current_map_file, configuration_basename=configuration_basename)
        return True



    def start_mapping_launch(self):
        self.carto.start_mapping()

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
        self._stale_patterns = {
            'loc': [
                '/opt/ros/humble/bin/ros2 launch slam_control localization.launch.py',
                'cartographer_ros cartographer_node',
                '__node:=map_server',
                '__node:=lifecycle_manager_map_server',
            ],
            'mapping': [
                '/opt/ros/humble/bin/ros2 launch slam_control imu_mapping.launch.py',
                'cartographer_ros cartographer_node',
            ],
            'update': [
                '/opt/ros/humble/bin/ros2 launch slam_control update_mapping.launch.py',
                'cartographer_ros cartographer_node',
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
            logger.info("结束之前cartographer进程")
            self.stop()

        self._cleanup_stale_processes(mode)

        cmd = self._build_command(mode, map_file, configuration_basename=configuration_basename)
        logger.info(f"启动: {' '.join(cmd)}")
        
        # 确保日志目录存在
        log_d = site_log_dir()
        if not log_d.endswith(os.sep):
            log_d = log_d + os.sep
        if not os.path.exists(log_d):
            os.makedirs(log_d, exist_ok=True)
        time_str = time.strftime("%Y%m%d_%H%M%S")
        log_file_path = os.path.join(log_d, f"log_cartographer_{time_str}.log")
        self.log_file = open(log_file_path, "a")
        
        self.process = subprocess.Popen(
            cmd, preexec_fn=os.setsid,
            stdout=self.log_file,
            stderr=subprocess.STDOUT,
            text=True
        )
        return self.process
    
    def _build_command(self, mode, map_file, configuration_basename=None):
        # 使用副本以避免修改全局列表
        if mode == 'update' and map_file is not None:
            cmd = list(Update_COMMAND)
            cmd[4] = f'map_filename:={map_file}'
        if mode == 'mapping':
            cmd = list(Mapping_COMMAND)  
        if mode == 'loc' and map_file is not None:
            cmd = list(Localization_Command)
            cmd[4] = f'map_filename:={map_file}'
            if configuration_basename:
                for idx, value in enumerate(cmd):
                    if str(value).startswith('configuration_basename:='):
                        cmd[idx] = f'configuration_basename:={configuration_basename}'
                        break
                else:
                    cmd.append(f'configuration_basename:={configuration_basename}')
            # start_robot_service / xiaoxin.service 已启动 wheel_odometry_ekf，避免第二套 EKF+/wheel_odom
            cmd.append('launch_wheel_odometry_ekf:=false')
        
        return cmd
    
    def stop(self):
        if self.process:
            pid = self.process.pid
            pgid = os.getpgid(pid)
            os.killpg(pgid, signal.SIGINT)
            self.process.wait()
            self.process = None
            if hasattr(self, 'log_file') and self.log_file:
                self.log_file.close()
                self.log_file = None
            time.sleep(1)


if __name__ == '__main__':
    manager = SlamProcessManager()
