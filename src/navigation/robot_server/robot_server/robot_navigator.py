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
        # 获取base_link相对于map的变换
        if self.tf_buffer.can_transform('map', 'base_link', rclpy.time.Time()):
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
        else :
            self.get_logger().warn("Cannot transform from 'map' to 'base_link'")
            x, y, yaw = 0.0, 0.0, 0.0  # 默认值或其他处理方式
        return x,y,yaw

    def goThroughPoses(self, poses, behavior_tree=''):
        """Send a `NavThroughPoses` action request."""
        if not self._wait_for_action_server(
            self.nav_through_poses_client, 'NavigateThroughPoses', timeout_sec=8.0
        ):
            return False

        goal_msg = NavigateThroughPoses.Goal()
        goal_msg.poses = poses
        goal_msg.behavior_tree = behavior_tree

        self.info(f'Navigating with {len(goal_msg.poses)} goals....')
        send_goal_future = self.nav_through_poses_client.send_goal_async(goal_msg,
                                                                         self._feedbackCallback)
        self._wait_for_future(send_goal_future)
        self.goal_handle = send_goal_future.result()

        if not self.goal_handle.accepted:
            self.error(f'Goal with {len(poses)} poses was rejected!')
            return False

        self.result_future = self.goal_handle.get_result_async()
        return True
    
    # 新增方法, 直接提供x,y,yaw导航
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
        """Send a `NavToPose` action request."""
        if not self._wait_for_action_server(
            self.nav_to_pose_client, 'NavigateToPose', timeout_sec=8.0
        ):
            return False

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose
        goal_msg.behavior_tree = behavior_tree
        self.goal_pub.publish(pose)
        self.info('Navigating to goal: ' + str(pose.pose.position.x) + ' ' +
                  str(pose.pose.position.y) + '...')
        send_goal_future = self.nav_to_pose_client.send_goal_async(goal_msg,
                                                                   self._feedbackCallback)
        if not self._wait_for_future(send_goal_future, timeout_sec=8.0):
            self.error('Timed out waiting for NavigateToPose goal response.')

            with self._pending_goal_lock:
                self._pending_goal_responses.append([send_goal_future, None])
            send_goal_future.add_done_callback(self._cancel_late_goal)
            return False
        self.goal_handle = send_goal_future.result()

        if not self.goal_handle.accepted:
            self.error('Goal to ' + str(pose.pose.position.x) + ' ' +
                       str(pose.pose.position.y) + ' was rejected!')
            return False

        self.result_future = self.goal_handle.get_result_async()
        return True

    def followWaypoints(self, poses):
        """Send a `FollowWaypoints` action request."""
        self.debug("Waiting for 'FollowWaypoints' action server")
        while not self.follow_waypoints_client.wait_for_server(timeout_sec=1.0):
            self.info("'FollowWaypoints' action server not available, waiting...")

        goal_msg = FollowWaypoints.Goal()
        goal_msg.poses = poses

        self.info(f'Following {len(goal_msg.poses)} goals....')
        send_goal_future = self.follow_waypoints_client.send_goal_async(goal_msg,
                                                                        self._feedbackCallback)
        self._wait_for_future(send_goal_future)
        self.goal_handle = send_goal_future.result()

        if not self.goal_handle.accepted:
            self.error(f'Following {len(poses)} waypoints request was rejected!')
            return False

        self.result_future = self.goal_handle.get_result_async()
        return True

    def spin(self, spin_dist=1.57, time_allowance=10):
        self.debug("Waiting for 'Spin' action server")
        if not self._wait_for_action_server(self.spin_client, 'Spin', timeout_sec=2.0):
            return False
        goal_msg = Spin.Goal()
        goal_msg.target_yaw = spin_dist
        goal_msg.time_allowance = Duration(sec=time_allowance)

        self.info(f'Spinning to angle {goal_msg.target_yaw}....')
        send_goal_future = self.spin_client.send_goal_async(goal_msg, self._feedbackCallback)
        if not self._wait_for_future(send_goal_future, timeout_sec=2.0):
            # 超时后的迟到响应仍须取消，避免任务已经退出后开始旋转。
            with self._pending_goal_lock:
                self._pending_goal_responses.append([send_goal_future, None])
            send_goal_future.add_done_callback(self._cancel_late_goal)
            return False
        self.goal_handle = send_goal_future.result()

        if not self.goal_handle.accepted:
            self.error('Spin request was rejected!')
            return False

        self.result_future = self.goal_handle.get_result_async()
        return True

    def backup(self, backup_dist=0.15, backup_speed=0.025, time_allowance=10):
        self.debug("Waiting for 'Backup' action server")
        while not self.backup_client.wait_for_server(timeout_sec=1.0):
            self.info("'Backup' action server not available, waiting...")
        goal_msg = BackUp.Goal()
        goal_msg.target = Point(x=float(backup_dist))
        goal_msg.speed = backup_speed
        goal_msg.time_allowance = Duration(sec=time_allowance)

        self.info(f'Backing up {goal_msg.target.x} m at {goal_msg.speed} m/s....')
        send_goal_future = self.backup_client.send_goal_async(goal_msg, self._feedbackCallback)
        self._wait_for_future(send_goal_future)
        self.goal_handle = send_goal_future.result()

        if not self.goal_handle.accepted:
            self.error('Backup request was rejected!')
            return False

        self.result_future = self.goal_handle.get_result_async()
        return True

    def assistedTeleop(self, time_allowance=30):
        self.debug("Wainting for 'assisted_teleop' action server")
        while not self.assisted_teleop_client.wait_for_server(timeout_sec=1.0):
            self.info("'assisted_teleop' action server not available, waiting...")
        goal_msg = AssistedTeleop.Goal()
        goal_msg.time_allowance = Duration(sec=time_allowance)

        self.info("Running 'assisted_teleop'....")
        send_goal_future = \
            self.assisted_teleop_client.send_goal_async(goal_msg, self._feedbackCallback)
        self._wait_for_future(send_goal_future)
        self.goal_handle = send_goal_future.result()

        if not self.goal_handle.accepted:
            self.error('Assisted Teleop request was rejected!')
            return False

        self.result_future = self.goal_handle.get_result_async()
        return True

    def followPath(self, path, controller_id='', goal_checker_id=''):
        """Send a `FollowPath` action request."""
        self.debug("Waiting for 'FollowPath' action server")
        if not self._wait_for_action_server(self.follow_path_client, 'FollowPath', timeout_sec=2.0):
            return False

        goal_msg = FollowPath.Goal()
        goal_msg.path = path
        goal_msg.controller_id = controller_id
        goal_msg.goal_checker_id = goal_checker_id

        self.info('Executing path...')
        send_goal_future = self.follow_path_client.send_goal_async(goal_msg,
                                                                   self._feedbackCallback)
        if not self._wait_for_future(send_goal_future, timeout_sec=2.0):
            with self._pending_goal_lock:
                self._pending_goal_responses.append([send_goal_future, None])
            send_goal_future.add_done_callback(self._cancel_late_goal)
            raise TimeoutError('FollowPath goal response timed out')
        self.goal_handle = send_goal_future.result()

        if not self.goal_handle.accepted:
            self.error('Follow path was rejected!')
            return False

        self.result_future = self.goal_handle.get_result_async()
        return True

    def cancelTask(self):
        """Cancel pending task request of any type."""
        self.info('Canceling current task.')
        if self.result_future:
            future = self.goal_handle.cancel_goal_async()
            # 收尾不受已经耗尽的运动预算影响，保留有限取消响应时间。
            end = time.monotonic() + 2.0
            while not future.done() and time.monotonic() < end:
                time.sleep(0.01)
            if not future.done():
                self.warn('Timed out waiting for task cancellation response.')
        return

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
        if not self.result_future:
            # task was cancelled or completed
            return True
        self._wait_for_future(self.result_future, timeout_sec=0.10)
        if self.result_future.done() and self.result_future.result():
            self.status = self.result_future.result().status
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
        """
        Send a `ComputePathToPose` action request.

        Internal implementation to get the full result, not just the path.
        """
        self.debug("Waiting for 'ComputePathToPose' action server")
        if not self._wait_for_action_server(
                self.compute_path_to_pose_client, 'ComputePathToPose', timeout_sec=2.0):
            raise TimeoutError('ComputePathToPose server unavailable')

        goal_msg = ComputePathToPose.Goal()
        goal_msg.start = start
        goal_msg.goal = goal
        goal_msg.planner_id = planner_id
        goal_msg.use_start = use_start

        self.info('Getting path...')
        send_goal_future = self.compute_path_to_pose_client.send_goal_async(goal_msg)
        if not self._wait_for_future(send_goal_future, timeout_sec=2.0):
            with self._pending_goal_lock:
                self._pending_goal_responses.append([send_goal_future, None])
            send_goal_future.add_done_callback(self._cancel_late_goal)
            raise TimeoutError('ComputePathToPose goal response timed out')
        self.goal_handle = send_goal_future.result()

        if not self.goal_handle.accepted:
            self.error('Get path was rejected!')
            return None

        self.result_future = self.goal_handle.get_result_async()
        if not self._wait_for_future(self.result_future, timeout_sec=3.0):
            self.cancelTask()
            raise TimeoutError('ComputePathToPose result timed out')
        self.status = self.result_future.result().status
        if self.status != GoalStatus.STATUS_SUCCEEDED:
            self.warn(f'Getting path failed with status code: {self.status}')
            return None

        return self.result_future.result().result

    def getPath(self, start, goal, planner_id='', use_start=False):
        """Send a `ComputePathToPose` action request."""
        rtn = self._getPathImpl(start, goal, planner_id, use_start)
        if not rtn:
            return None
        else:
            return rtn.path

    def getPathThroughPoses(self, start, goals, planner_id='', use_start=False):
        """Send a `ComputePathThroughPoses` action request."""
        self.debug("Waiting for 'ComputePathThroughPoses' action server")
        while not self.compute_path_through_poses_client.wait_for_server(timeout_sec=1.0):
            self.info("'ComputePathThroughPoses' action server not available, waiting...")

        goal_msg = ComputePathThroughPoses.Goal()
        goal_msg.start = start
        goal_msg.goals = goals
        goal_msg.planner_id = planner_id
        goal_msg.use_start = use_start

        self.info('Getting path...')
        send_goal_future = self.compute_path_through_poses_client.send_goal_async(goal_msg)
        self._wait_for_future(send_goal_future)
        self.goal_handle = send_goal_future.result()

        if not self.goal_handle.accepted:
            self.error('Get path was rejected!')
            return None

        self.result_future = self.goal_handle.get_result_async()
        self._wait_for_future(self.result_future)
        self.status = self.result_future.result().status
        if self.status != GoalStatus.STATUS_SUCCEEDED:
            self.warn(f'Getting path failed with status code: {self.status}')
            return None

        return self.result_future.result().result.path

    def _smoothPathImpl(self, path, smoother_id='', max_duration=2.0, check_for_collision=False):
        """
        Send a `SmoothPath` action request.

        Internal implementation to get the full result, not just the path.
        """
        self.debug("Waiting for 'SmoothPath' action server")
        while not self.smoother_client.wait_for_server(timeout_sec=1.0):
            self.info("'SmoothPath' action server not available, waiting...")

        goal_msg = SmoothPath.Goal()
        goal_msg.path = path
        goal_msg.max_smoothing_duration = rclpyDuration(seconds=max_duration).to_msg()
        goal_msg.smoother_id = smoother_id
        goal_msg.check_for_collisions = check_for_collision

        self.info('Smoothing path...')
        send_goal_future = self.smoother_client.send_goal_async(goal_msg)
        self._wait_for_future(send_goal_future)
        self.goal_handle = send_goal_future.result()

        if not self.goal_handle.accepted:
            self.error('Smooth path was rejected!')
            return None

        self.result_future = self.goal_handle.get_result_async()
        self._wait_for_future(self.result_future)
        self.status = self.result_future.result().status
        if self.status != GoalStatus.STATUS_SUCCEEDED:
            self.warn(f'Getting path failed with status code: {self.status}')
            return None

        return self.result_future.result().result

    def smoothPath(self, path, smoother_id='', max_duration=2.0, check_for_collision=False):
        """Send a `SmoothPath` action request."""
        rtn = self._smoothPathImpl(
            path, smoother_id, max_duration, check_for_collision)
        if not rtn:
            return None
        else:
            return rtn.path

    def changeMap(self, map_filepath):
        """Change the current static map in the map server."""
        while not self.change_maps_srv.wait_for_service(timeout_sec=1.0):
            self.info('change map service not available, waiting...')
        req = LoadMap.Request()
        req.map_url = map_filepath
        future = self.change_maps_srv.call_async(req)
        self._wait_for_future(future)
        status = future.result().result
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
        """Get the global costmap."""
        while not self.get_costmap_global_srv.wait_for_service(timeout_sec=1.0):
            self.info('Get global costmaps service not available, waiting...')
        req = GetCostmap.Request()
        future = self.get_costmap_global_srv.call_async(req)
        self._wait_for_future(future)
        return future.result().map

    def getLocalCostmap(self):
        """Get the local costmap."""
        while not self.get_costmap_local_srv.wait_for_service(timeout_sec=1.0):
            self.info('Get local costmaps service not available, waiting...')
        req = GetCostmap.Request()
        future = self.get_costmap_local_srv.call_async(req)
        self._wait_for_future(future)
        return future.result().map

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

    def _waitForNodeToActivate(self, node_name, timeout=-1):
        # Waits for the node within the tester namespace to become active
        self.debug(f'Waiting for {node_name} to become active..(timeout: {timeout}s)')
        node_service = f'{node_name}/get_state'
        state_client = self.create_client(GetState, node_service)
        service_start_time = time.time()
        while not state_client.wait_for_service(timeout_sec=1.0):
            if timeout > 0 and (time.time() - service_start_time) > timeout:
                self.error(f'Timeout waiting for {node_service} to become available!')
                return False
            self.info(f'{node_service} service not available, waiting...')

        req = GetState.Request()
        state = 'unknown'
        while state != 'active':
            self.debug(f'Getting {node_name} state...')
            future = state_client.call_async(req)
            self._wait_for_future(future)
            if future.result() is not None:
                state = future.result().current_state.label
                self.debug(f'Result of get_state: {state}')
            time.sleep(2)
        return True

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
