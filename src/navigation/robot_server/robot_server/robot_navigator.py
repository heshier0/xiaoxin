#! /usr/bin/env python3
# Copyright 2021 Samsung Research America
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.


from enum import Enum
from contextlib import contextmanager
import math
import threading
import time

from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from geometry_msgs.msg import PoseStamped
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import State
from nav2_msgs.action import AssistedTeleop, BackUp, Spin
from nav2_msgs.action import ComputePathThroughPoses, ComputePathToPose
from nav2_msgs.action import FollowPath, FollowWaypoints, NavigateThroughPoses, NavigateToPose
from nav2_msgs.action import SmoothPath
from nav2_msgs.srv import ClearEntireCostmap, GetCostmap, LoadMap, ManageLifecycleNodes

import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration as rclpyDuration
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSHistoryPolicy
from rclpy.qos import QoSProfile, QoSReliabilityPolicy
from tf2_ros import TransformListener, Buffer
from robot_server.navigation_errors import PoseUnavailableError


class TaskResult(Enum):
    UNKNOWN = 0
    SUCCEEDED = 1
    CANCELED = 2
    FAILED = 3
    IDLE = 4


class BasicNavigator(Node):

    def __init__(self, node_name='basic_navigator', namespace=''):
        super().__init__(node_name=node_name, namespace=namespace)
        self.initial_pose = PoseStamped()
        self.initial_pose.header.frame_id = 'map'
        self.goal_handle = None
        self.result_future = None
        self.feedback = None
        self.status = TaskResult.IDLE
        self._operation_local = threading.local()
        self._pending_goal_lock = threading.Lock()
        self._pending_goal_responses = []
        self._motion_goal_lock = threading.Lock()
        self._motion_tasks = {}

        self.initial_pose_received = False
        self.nav_through_poses_client = ActionClient(self,
                                                     NavigateThroughPoses,
                                                     'navigate_through_poses')
        self.nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.follow_waypoints_client = ActionClient(self, FollowWaypoints, 'follow_waypoints')
        self.follow_path_client = ActionClient(self, FollowPath, 'follow_path')
        self.compute_path_to_pose_client = ActionClient(self, ComputePathToPose,
                                                        'compute_path_to_pose')
        self.compute_path_through_poses_client = ActionClient(self, ComputePathThroughPoses,
                                                              'compute_path_through_poses')
        self.smoother_client = ActionClient(self, SmoothPath, 'smooth_path')
        self.spin_client = ActionClient(self, Spin, 'spin')
        self.backup_client = ActionClient(self, BackUp, 'backup')
        self.assisted_teleop_client = ActionClient(self, AssistedTeleop, 'assisted_teleop')
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped,
                                                      'initialpose',
                                                      10)
        self.amcl_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', self._amclPoseCallback, 10)
        self.change_maps_srv = self.create_client(LoadMap, 'map_server/load_map')
        self.clear_costmap_global_srv = self.create_client(
            ClearEntireCostmap, 'global_costmap/clear_entirely_global_costmap')
        self.clear_costmap_local_srv = self.create_client(
            ClearEntireCostmap, 'local_costmap/clear_entirely_local_costmap')
        self.get_costmap_global_srv = self.create_client(GetCostmap, 'global_costmap/get_costmap')
        self.get_costmap_local_srv = self.create_client(GetCostmap, 'local_costmap/get_costmap')

        self._collision_state_client = self.create_client(GetState, '/collision_monitor/get_state')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.goal_pub = self.create_publisher(PoseStamped, '/task_goal', 10)

    def _wait_for_future(self, future, timeout_sec=None):
        """服务和动作等待服从调用线程的剩余预算，不占用定位执行器。"""
        end = None if timeout_sec is None else time.monotonic() + timeout_sec
        if self._operation_remaining(end) <= 0:
            return False
        while not future.done():
            remaining = self._operation_remaining(end)
            if remaining <= 0:
                return False
            time.sleep(min(0.01, remaining))
        return True

    @contextmanager
    def operation_budget(self, deadline, canceled=None):
        """嵌套预算只收紧；线程隔离避免改变定位及其它只读调用的时限。"""
        if not hasattr(self, '_operation_local'):
            self._operation_local = threading.local()
        local = self._operation_local
        previous = getattr(local, 'budget', (None, None))
        parent, parent_cancel = previous
        effective = min(parent, deadline) if parent is not None and deadline is not None else (
            parent if deadline is None else deadline)
        local.budget = (effective, canceled or parent_cancel)
        try:
            yield
        finally:
            local.budget = previous

    def _operation_remaining(self, deadline=None):
        local = getattr(self, '_operation_local', None)
        parent, canceled = getattr(local, 'budget', (None, None))
        if canceled is not None and canceled():
            return 0.0
        limits = [v for v in (deadline, parent) if v is not None]
        return max(0.0, min(limits) - time.monotonic()) if limits else float('inf')

    def _wait_for_action_server(self, client, action_name, timeout_sec=8.0):
        """Wait for an action server with a bounded timeout."""
        self.debug(f"Waiting for '{action_name}' action server")
        start_time = time.monotonic()
        while True:
            remaining = self._operation_remaining(
                None if timeout_sec is None else start_time + timeout_sec)
            if remaining <= 0:
                return False
            if client.wait_for_server(timeout_sec=min(0.2, remaining)):
                return True
            self.info(f"'{action_name}' action server not available, waiting...")
            if timeout_sec is not None and (time.monotonic() - start_time) >= timeout_sec:
                self.error(f"Timed out waiting for '{action_name}' action server after {timeout_sec:.1f}s")
                return False
    def _goal_response(self, client, goal, action_name, timeout_sec=8.0, feedback=False):
        """所有动作响应都有时限；迟到目标仍纳入取消与终态确认。"""
        future = (client.send_goal_async(goal, self._feedbackCallback) if feedback
                  else client.send_goal_async(goal))
        if not self._wait_for_future(future, timeout_sec=timeout_sec):
            with self._pending_goal_lock:
                self._pending_goal_responses.append([future, None])
            future.add_done_callback(self._cancel_late_goal)
            raise TimeoutError(action_name + ' goal response timed out')
        handle = future.result()
        if handle is None:
            raise TimeoutError(action_name + ' goal response was empty')
        return handle if handle.accepted else None

    def _start_motion(self, client, goal, action_name, timeout_sec=8.0):
        """每个动作保留自己的句柄；旧动作未终止时禁止覆盖控制权。"""
        with self._motion_goal_lock:
            if not self.isTaskComplete():
                raise RuntimeError('Previous motion has not reached a terminal state')
            if not self._wait_for_action_server(client, action_name, timeout_sec):
                raise TimeoutError(action_name + ' action server unavailable')
            handle = self._goal_response(client, goal, action_name, timeout_sec, feedback=True)
            if handle is None:
                return False
            result = handle.get_result_async()
            self._motion_tasks[action_name] = (handle, result)
            # 对外查询仍表示当前运动；规划和平滑动作不再覆盖这些字段。
            self.goal_handle, self.result_future = handle, result
            self.feedback = None
            self.status = TaskResult.UNKNOWN
            return True

    def _action_result(self, client, goal, action_name, timeout_sec):
        """只读规划动作使用局部句柄，不改变正在跟踪的运动结果。"""
        if not self._wait_for_action_server(client, action_name, timeout_sec=2.0):
            raise TimeoutError(action_name + ' server unavailable')
        handle = self._goal_response(client, goal, action_name, timeout_sec=2.0)
        if handle is None:
            raise TimeoutError(action_name + ' computation request was rejected')
        result = handle.get_result_async()
        if not self._wait_for_future(result, timeout_sec=timeout_sec):
            # 即使规划响应超时，也先确认旧目标结束再允许下一次运动。
            with self._pending_goal_lock:
                self._pending_goal_responses.append([None, result])
            handle.cancel_goal_async()
            raise TimeoutError(action_name + ' result timed out')
        response = result.result()
        if response is None or response.status != GoalStatus.STATUS_SUCCEEDED:
            return None
        return response.result

    def _cancel_late_goal(self, future):
        """只取消迟到响应对应的目标，不影响后来启动的任务。"""
        try:
            handle = future.result()
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
            with self._pending_goal_lock:
                for pending in list(self._pending_goal_responses):
                    if pending[0] is future:
                        if handle is not None and handle.accepted:
                            pending[1] = handle.get_result_async()
                        else:
                            self._pending_goal_responses.remove(pending)
        except Exception as error:
            self.error('Failed to cancel late goal: ' + str(error))

    def destroy_node(self):
        self.nav_through_poses_client.destroy()
        self.nav_to_pose_client.destroy()
        self.follow_waypoints_client.destroy()
        self.follow_path_client.destroy()
        self.compute_path_to_pose_client.destroy()
        self.compute_path_through_poses_client.destroy()
        self.smoother_client.destroy()
        self.spin_client.destroy()
        self.backup_client.destroy()
        super().destroy_node()

    def setInitialPose(self, initial_pose):
        """Set the initial pose to the localization system."""
        self.initial_pose_received = False
        self.initial_pose = initial_pose
        self._setInitialPose()
    
    def setInitialPoseByPoint(self, x, y, yaw, global_search=False):
        pose = PoseStamped()
        pose.header.frame_id = 'map_global' if global_search else 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        self.setInitialPose(pose)
        return (
            int(pose.header.stamp.sec) * 1_000_000_000
            + int(pose.header.stamp.nanosec)
        )

    def setInitialPoseByPointWithCovariance(
            self, x, y, yaw, xy_std=0.35, yaw_std=0.26):
        """Publish an AMCL initial pose with explicit uncertainty.

        The old Cartographer integration treated /initialpose as a trajectory
        replacement and published zero covariance.  AMCL is designed to use a
        probabilistic prior, so the dock/manual hint should describe a search
        region rather than pretend to be exact.
        """
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        msg.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)
        xy_var = max(1.0e-6, float(xy_std) ** 2)
        yaw_var = max(1.0e-6, float(yaw_std) ** 2)
        msg.pose.covariance[0] = xy_var
        msg.pose.covariance[7] = xy_var
        msg.pose.covariance[35] = yaw_var
        self.initial_pose_received = False
        self.initial_pose_pub.publish(msg)
        self.info(
            'Publishing AMCL initial pose: '
            f'x={float(x):.3f} y={float(y):.3f} yaw={float(yaw):.3f} '
            f'xy_std={float(xy_std):.3f} yaw_std={float(yaw_std):.3f}')
        return (
            int(msg.header.stamp.sec) * 1_000_000_000
            + int(msg.header.stamp.nanosec)
        )

    # TODO 从/odom获取数据

    def getCurrentPose(self):
        # 查询失败必须显式上报，地图原点是合法车位，不能用作失败哨兵。
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=0.1))
            
            x = transform.transform.translation.x
            y = transform.transform.translation.y
            
            # 从四元数提取yaw角
            qx = transform.transform.rotation.x
            qy = transform.transform.rotation.y
            qz = transform.transform.rotation.z
            qw = transform.transform.rotation.w
            
            # 计算yaw角 (from quaternion)
            yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
            if not all(math.isfinite(v) for v in (x, y, yaw)):
                raise ValueError('nonfinite map pose')
        except Exception as error:
            raise PoseUnavailableError('map->base_link pose unavailable') from error
        return x,y,yaw

    def goThroughPoses(self, poses, behavior_tree=''):
        goal = NavigateThroughPoses.Goal()
        goal.poses, goal.behavior_tree = poses, behavior_tree
        return self._start_motion(self.nav_through_poses_client, goal, 'NavigateThroughPoses')

    def goToPoseByPoint(self, x, y, yaw, behavior_tree=''):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        # 四元数计算
        qz = math.sin(yaw / 2.0)
        qw = math.cos(yaw / 2.0)
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return self.goToPose(pose, behavior_tree=behavior_tree)
    
    # 新增方法, 直接提供点列表导航，每个点为(x,y,yaw)元组
    def followWaypointsByList(self, waypoints):
        poses = []
        for wp in waypoints:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = wp[0]
            pose.pose.position.y = wp[1]
            qz = math.sin(wp[2] / 2.0)
            qw = math.cos(wp[2] / 2.0)
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
            poses.append(pose)
        return self.followWaypoints(poses)

    def goThroughPosesByList(self, waypoints):
        poses = []
        for wp in waypoints:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = wp[0]
            pose.pose.position.y = wp[1]
            qz = math.sin(wp[2] / 2.0)
            qw = math.cos(wp[2] / 2.0)
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
            poses.append(pose)
        return self.goThroughPoses(poses)

    def goToPose(self, pose, behavior_tree=''):
        goal = NavigateToPose.Goal()
        goal.pose, goal.behavior_tree = pose, behavior_tree
        self.goal_pub.publish(pose)
        return self._start_motion(self.nav_to_pose_client, goal, 'NavigateToPose')

    def followWaypoints(self, poses):
        goal = FollowWaypoints.Goal()
        goal.poses = poses
        return self._start_motion(self.follow_waypoints_client, goal, 'FollowWaypoints')

    def spin(self, spin_dist=1.57, time_allowance=10):
        goal = Spin.Goal()
        goal.target_yaw = spin_dist
        goal.time_allowance = Duration(sec=time_allowance)
        return self._start_motion(self.spin_client, goal, 'Spin', timeout_sec=2.0)

    def backup(self, backup_dist=0.15, backup_speed=0.025, time_allowance=10):
        goal = BackUp.Goal()
        goal.target = Point(x=float(backup_dist))
        goal.speed = backup_speed
        goal.time_allowance = Duration(sec=time_allowance)
        return self._start_motion(self.backup_client, goal, 'BackUp')

    def assistedTeleop(self, time_allowance=30):
        goal = AssistedTeleop.Goal()
        goal.time_allowance = Duration(sec=time_allowance)
        return self._start_motion(self.assisted_teleop_client, goal, 'AssistedTeleop')

    def followPath(self, path, controller_id='', goal_checker_id=''):
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id, goal.goal_checker_id = controller_id, goal_checker_id
        return self._start_motion(self.follow_path_client, goal, 'FollowPath', timeout_sec=2.0)

    def cancelTask(self):
        """取消各运动自己的目标；终态由 isTaskComplete 继续确认。"""
        tasks = list(self._motion_tasks.values())
        for handle, result in tasks:
            if not result.done():
                future = handle.cancel_goal_async()
                end = time.monotonic() + 2.0
                while not future.done() and time.monotonic() < end:
                    time.sleep(0.01)
                if not future.done():
                    self.warn('Timed out waiting for task cancellation response.')

    def forget_stopped_navigation_goals(self):
        """仅在旧导航核心进程组已退出后丢弃它的动作句柄。"""
        with self._motion_goal_lock, self._pending_goal_lock:
            self._pending_goal_responses.clear()
            self._motion_tasks.clear()
            self.goal_handle = self.result_future = self.feedback = None
            self.status = TaskResult.IDLE

    def collision_monitor_active(self):
        client = self._collision_state_client
        if not client.service_is_ready():
            return False
        try:
            future = client.call_async(GetState.Request())
            if not self._wait_for_future(future, timeout_sec=0.3):
                client.remove_pending_request(future)
                return False
            response = future.result()
        except Exception as error:
            self.warn(f'查询碰撞监控状态失败：{error}')
            return False
        return response is not None and response.current_state.id == State.PRIMARY_STATE_ACTIVE

    def isTaskComplete(self):
        """Check if the task request of any type is complete yet."""
        # 响应超时不代表动作不存在；迟到目标必须确认拒绝或终止后才能交接。
        with self._pending_goal_lock:
            for pending in list(self._pending_goal_responses):
                result = pending[1]
                try:
                    if result is None or not result.done() or result.result() is None:
                        return False
                except Exception:
                    return False
                self._pending_goal_responses.remove(pending)
        for _, result in list(getattr(self, '_motion_tasks', {}).values()):
            if not result.done() or result.result() is None:
                return False
        result = self.result_future
        if not result:
            # task was cancelled or completed
            return True
        self._wait_for_future(result, timeout_sec=0.10)
        if result.done() and result.result():
            self.status = result.result().status
            if self.status != GoalStatus.STATUS_SUCCEEDED:
                self.debug(f'Task with failed with status code: {self.status}')
                return True
        else:
            # Timed out, still processing, not complete yet
            return False

        self.debug('Task succeeded!')
        return True

    def getFeedback(self):
        """Get the pending action feedback message."""
        return self.feedback

    def getResult(self):
        """Get the pending action result message."""
        if self.status == GoalStatus.STATUS_SUCCEEDED:
            return TaskResult.SUCCEEDED
        elif self.status == GoalStatus.STATUS_ABORTED:
            return TaskResult.FAILED
        elif self.status == GoalStatus.STATUS_CANCELED:
            return TaskResult.CANCELED
        else:
            return TaskResult.UNKNOWN

    def waitUntilNav2Active(self, navigator='bt_navigator', timeout=10.0):
        """Block until the full navigation system is up and running."""
        return self._waitForNodeToActivate(navigator, timeout)

    def _getPathImpl(self, start, goal, planner_id='', use_start=False):
        request = ComputePathToPose.Goal()
        request.start, request.goal = start, goal
        request.planner_id, request.use_start = planner_id, use_start
        return self._action_result(
            self.compute_path_to_pose_client, request, 'ComputePathToPose', 3.0)

    def getPath(self, start, goal, planner_id='', use_start=False):
        """Send a `ComputePathToPose` action request."""
        rtn = self._getPathImpl(start, goal, planner_id, use_start)
        if not rtn:
            return None
        else:
            return rtn.path

    def getPathThroughPoses(self, start, goals, planner_id='', use_start=False):
        request = ComputePathThroughPoses.Goal()
        request.start, request.goals = start, goals
        request.planner_id, request.use_start = planner_id, use_start
        result = self._action_result(
            self.compute_path_through_poses_client, request, 'ComputePathThroughPoses', 3.0)
        return result.path if result is not None else None

    def _smoothPathImpl(self, path, smoother_id='', max_duration=2.0, check_for_collision=False):
        request = SmoothPath.Goal()
        request.path = path
        request.max_smoothing_duration = rclpyDuration(seconds=max_duration).to_msg()
        request.smoother_id = smoother_id
        request.check_for_collisions = check_for_collision
        return self._action_result(
            self.smoother_client, request, 'SmoothPath', max_duration + 2.0)

    def smoothPath(self, path, smoother_id='', max_duration=2.0, check_for_collision=False):
        """Send a `SmoothPath` action request."""
        rtn = self._smoothPathImpl(
            path, smoother_id, max_duration, check_for_collision)
        if not rtn:
            return None
        else:
            return rtn.path

    def _call_service(self, client, request, name, timeout_sec=8.0):
        """服务发现与响应共用一个有界窗口。"""
        deadline = time.monotonic() + timeout_sec
        remaining = self._operation_remaining(deadline)
        if remaining <= 0 or not client.wait_for_service(timeout_sec=remaining):
            raise TimeoutError(name + ' service unavailable')
        future = client.call_async(request)
        if not self._wait_for_future(future, timeout_sec=self._operation_remaining(deadline)):
            raise TimeoutError(name + ' response timed out')
        result = future.result()
        if result is None:
            raise TimeoutError(name + ' returned no response')
        return result

    def changeMap(self, map_filepath):
        """Change the current static map in the map server."""
        req = LoadMap.Request()
        req.map_url = map_filepath
        status = self._call_service(self.change_maps_srv, req, 'LoadMap').result
        if status != LoadMap.Response().RESULT_SUCCESS:
            self.error('Change map request failed!')
        else:
            self.info('Change map request was successful!')
        return

    def clearAllCostmaps(self):
        """Clear all costmaps."""
        self.clearLocalCostmap()
        self.clearGlobalCostmap()
        return

    def clearLocalCostmap(self):
        """Clear local costmap."""
        remaining = self._operation_remaining(time.monotonic() + 2.0)
        if remaining <= 0 or not self.clear_costmap_local_srv.wait_for_service(timeout_sec=remaining):
            raise TimeoutError('Local costmap service unavailable')
        req = ClearEntireCostmap.Request()
        future = self.clear_costmap_local_srv.call_async(req)
        if not self._wait_for_future(future, timeout_sec=2.0):
            raise TimeoutError('Local costmap clear timed out')
        future.result()
        return

    def clearGlobalCostmap(self):
        """Clear global costmap."""
        remaining = self._operation_remaining(time.monotonic() + 2.0)
        if remaining <= 0 or not self.clear_costmap_global_srv.wait_for_service(timeout_sec=remaining):
            raise TimeoutError('Global costmap service unavailable')
        req = ClearEntireCostmap.Request()
        future = self.clear_costmap_global_srv.call_async(req)
        if not self._wait_for_future(future, timeout_sec=2.0):
            raise TimeoutError('Global costmap clear timed out')
        future.result()
        return

    def getGlobalCostmap(self):
        return self._call_service(self.get_costmap_global_srv, GetCostmap.Request(), 'getGlobalCostmap').map

    def getLocalCostmap(self):
        return self._call_service(self.get_costmap_local_srv, GetCostmap.Request(), 'getLocalCostmap').map

    def lifecycleStartup(self):
        """Startup nav2 lifecycle system."""
        self.info('Starting up lifecycle nodes based on lifecycle_manager.')
        for srv_name, srv_type in self.get_service_names_and_types():
            if srv_type[0] == 'nav2_msgs/srv/ManageLifecycleNodes':
                self.info(f'Starting up {srv_name}')
                mgr_client = self.create_client(ManageLifecycleNodes, srv_name)
                while not mgr_client.wait_for_service(timeout_sec=1.0):
                    self.info(f'{srv_name} service not available, waiting...')
                req = ManageLifecycleNodes.Request()
                req.command = ManageLifecycleNodes.Request().STARTUP
                future = mgr_client.call_async(req)

                # starting up requires a full map->odom->base_link TF tree
                # so if we're not successful, try forwarding the initial pose
                while True:
                    self._wait_for_future(future, timeout_sec=0.10)
                    if not future.done():
                        self._waitForInitialPose()
                    else:
                        break
        self.info('Nav2 is ready for use!')
        return

    def lifecycleShutdown(self):
        """Shutdown nav2 lifecycle system."""
        self.info('Shutting down lifecycle nodes based on lifecycle_manager.')
        for srv_name, srv_type in self.get_service_names_and_types():
            if srv_type[0] == 'nav2_msgs/srv/ManageLifecycleNodes':
                self.info(f'Shutting down {srv_name}')
                mgr_client = self.create_client(ManageLifecycleNodes, srv_name)
                while not mgr_client.wait_for_service(timeout_sec=1.0):
                    self.info(f'{srv_name} service not available, waiting...')
                req = ManageLifecycleNodes.Request()
                req.command = ManageLifecycleNodes.Request().SHUTDOWN
                future = mgr_client.call_async(req)
                self._wait_for_future(future)
                future.result()
        return

    def _waitForNodeToActivate(self, node_name, timeout=10.0):
        deadline = time.monotonic() + (timeout if timeout > 0 else 10.0)
        client = self.create_client(GetState, f'{node_name}/get_state')
        try:
            while self._operation_remaining(deadline) > 0:
                try:
                    result = self._call_service(
                        client, GetState.Request(), node_name,
                        timeout_sec=min(1.0, self._operation_remaining(deadline)))
                    if result.current_state.label == 'active':
                        return True
                except TimeoutError:
                    pass
                time.sleep(min(0.1, self._operation_remaining(deadline)))
            return False
        finally:
            self.destroy_client(client)

    def _waitForInitialPose(self):
        while not self.initial_pose_received:
            self.info('Setting initial pose')
            self._setInitialPose()
            self.info('Waiting for amcl_pose to be received')
            time.sleep(1.0)
        return

    def _amclPoseCallback(self, msg):
        self.debug('Received amcl pose')
        self.initial_pose_received = True
        return

    def _feedbackCallback(self, msg):
        self.debug('Received action feedback message')
        self.feedback = msg.feedback
        return

    def _setInitialPose(self):
        msg = PoseWithCovarianceStamped()
        msg.pose.pose = self.initial_pose.pose
        msg.header.frame_id = self.initial_pose.header.frame_id
        msg.header.stamp = self.initial_pose.header.stamp
        self.info('Publishing Initial Pose')
        self.initial_pose_pub.publish(msg)
        return

    def info(self, msg):
        self.get_logger().info(msg)
        return

    def warn(self, msg):
        self.get_logger().warn(msg)
        return

    def error(self, msg):
        self.get_logger().error(msg)
        return

    def debug(self, msg):
        self.get_logger().debug(msg)
        return
