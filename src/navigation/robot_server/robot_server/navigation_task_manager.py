import logging
import math
import os
import json
import tempfile
import shutil
import threading
import time

from geometry_msgs.msg import PoseStamped, Twist
from slam_control.motion_safety import forward_scan_is_safe, rotation_scan_is_safe, scan_pose_sweep_is_safe
from robot_server.navigation_errors import PoseUnavailableError
from slam_control.recent_retrace import retrace_progress


logger = logging.getLogger("NavigationTaskManager")

DEPTH_STATUS_MAX_AGE = float(os.environ.get("ROBOT_DEPTH_STATUS_MAX_AGE", "10.0"))
# Keep this constant in the task-manager module because the final-goal
# convergence loop executes here, not in http_server.py.
SINGLE_FINAL_STABLE_HOLD_SEC = float(
    os.environ.get("ROBOT_SINGLE_FINAL_STABLE_HOLD_SEC", "0.6"))
NAV_DIAGNOSTIC_STALL_SEC = max(
    5.0, float(os.environ.get("ROBOT_NAV_DIAGNOSTIC_STALL_SEC", "40")))
DOCK_GEOMETRY_EPSILON_M = 0.001


def navigation_stall_elapsed(baseline_pose, baseline_time, pose, now):
    """仅平移刷新停滞时间，原地摆头不能充当路径进展。"""
    moved = math.hypot(pose[0] - baseline_pose[0], pose[1] - baseline_pose[1])
    if moved >= 0.08:
        return pose, now, 0.0
    return baseline_pose, baseline_time, now - baseline_time


def obstacle_signature(scan):
    """粗粒度观测用于等待环境改变，不把时间戳或单条噪声当作新通路。"""
    if scan is None or len(getattr(scan, 'ranges', ())) < 100:
        return None
    sectors = []
    for sector in range(12):
        chunk = scan.ranges[len(scan.ranges) * sector // 12:len(scan.ranges) * (sector + 1) // 12]
        valid = sorted(r for r in chunk if math.isfinite(r) and scan.range_min <= r <= scan.range_max)
        sectors.append(min(16, int(valid[len(valid) // 5] / 0.25)) if valid else -1)
    return sectors


def depth_obstacle_status_error(
        required, status, status_age,
        max_age=DEPTH_STATUS_MAX_AGE,
        max_front_corridor_points=3, min_closest_x=0.8,
        require_clear_on_start=False):
    if not required:
        return None

    if not isinstance(status, dict):
        return 'depth_obstacles_not_ready'

    if 'pipeline_ready' in status:
        if status.get('pipeline_ready') is not True:
            return 'depth_obstacles_not_ready'
    elif status.get('healthy') is not True:
        return 'depth_obstacles_not_ready'

    if not (0.0 <= status_age <= max_age):
        return 'depth_obstacles_not_ready'

    output_points = status.get('output_points')
    if isinstance(output_points, (int, float)) and output_points == 0:
        return None

    if not require_clear_on_start:
        return None

    front_points = status.get('front_corridor_points', 0)
    closest_x = status.get('closest_x')

    if isinstance(front_points, (int, float)) and (
            front_points > max_front_corridor_points):
        return 'depth_false_obstacle'

    if isinstance(closest_x, (int, float)) and closest_x < min_closest_x:
        return 'depth_false_obstacle'

    return None


def depth_obstacle_status_ready(required, status, status_age, max_age=DEPTH_STATUS_MAX_AGE):
    return depth_obstacle_status_error(
        required, status, status_age, max_age=max_age) is None


def is_near_docked_pose(current_pose, home_pose, max_distance, max_yaw_error):
    """Return whether the robot is near tag_0 and facing the back-in dock heading."""
    if not current_pose or not home_pose:
        return False
    current_x, current_y, current_yaw = map(float, current_pose)
    home_x = float(home_pose['x'])
    home_y = float(home_pose['y'])
    dock_yaw = float(home_pose.get('theta', 0.0)) + math.pi
    yaw_error = abs(math.atan2(
        math.sin(current_yaw - dock_yaw),
        math.cos(current_yaw - dock_yaw)))
    return (
        math.hypot(current_x - home_x, current_y - home_y) <= float(max_distance) and
        yaw_error <= float(max_yaw_error)
    )


class NavigationTaskManager:
    """Own navigation task lifecycle outside the HTTP API layer.

    This is the first-stage boundary extraction: task threading, cancellation,
    and high-level task orchestration live here, while existing navigation
    helpers remain on NavigationServer until they can be moved behind cleaner
    ROS/Nav2 interfaces.
    """

    def __init__(self, server, robot_state_cls, task_result_cls):
        self.server = server
        self.RobotState = robot_state_cls
        self.TaskResult = task_result_cls
        self.nav_thread = None
        self.active = threading.Event()
        self._cancel_requested = threading.Event()
        self._lifecycle_lock = threading.RLock()
        self._last_queue_summary = None
        self._last_queue_summary_lock = threading.Lock()
        state_path = getattr(server, "state_dir_path", None)
        self._task_result_path = (
            os.path.join(state_path, "navigation_task_result.json")
            if state_path else None)
        self._task_result_lock = threading.Lock()
        self._pending_task_results = []
        self._request_history = []
        self._navigation_failure = None
        self._recovery_blocked_motion = None
        self._recovery_lock = threading.Lock()
        self._recovery_status = {'level': 0, 'state': 'idle'}
        self._recovery_tried_exits = set()
        self._task_result = self._load_task_result()
        dropped_unackable = getattr(self, "_dropped_unackable_pending", 0)
        if dropped_unackable:
            logger.warning(
                "丢弃 %s 条没有 attempt_id 的待确认结果，避免空编号反复调用确认接口",
                dropped_unackable)
        if self._task_result and self._task_result.get("status") == "RUNNING":
            attempt_id = self._task_result.get("attempt_id")
            task_id = self._task_result.get("task_id")
            if task_id and not attempt_id:
                logger.warning(
                    "重启中断的任务没有 attempt_id，不再等待确认: task_id=%s", task_id)
            self._task_result.update({
                "status": "INTERRUPTED",
                "reason_code": "PROCESS_RESTARTED",
                "reason": "Robot service restarted before the task reached a terminal state.",
                "finished_at": time.time(),
                "acknowledged": not (task_id and attempt_id),
            })
            self._persist_task_result(self._task_result)
        elif dropped_unackable:
            self._persist_task_result(self._task_result)

    def __getattr__(self, name):
        return getattr(self.server, name)

    def request_allowed(self):
        if self.active.is_set():
            return False
        state = self.server._get_state()
        if state in (
            self.RobotState.NAVIGATING,
            self.RobotState.CANCELLING,
            self.RobotState.DOCKING,
            self.RobotState.LEAVING_CHARGER,
        ):
            return False
        allowed_states = (self.RobotState.IDLE, self.RobotState.CHARGING)
        error_state = getattr(self.RobotState, "ERROR", None)
        if error_state is not None:
            allowed_states += (error_state,)
        if state not in allowed_states:
            return False
        return True

    def start_single(self, pose, task_context=None):
        return self._start_task('SINGLE', pose, task_context)

    def start_waypoints(self, queue_request):
        return self._start_task('WAYPOINTS', queue_request)

    def start_go_home(self, pose, task_context=None):
        if not self._claim_task(task_context):
            return False
        self.nav_thread = threading.Thread(
            target=self.run_go_home_task,
            args=(pose, task_context),
            name="GoHomeTask",
        )
        self.nav_thread.start()
        return True

    def cancel(self):
        with self._lifecycle_lock:
            task_running = self.active.is_set() or (
                self.nav_thread is not None and self.nav_thread.is_alive()
            )
            if not task_running:
                self.server.navigator.cancelTask()
                docking_client = getattr(self.server, 'docking_client', None)
                if docking_client:
                    docking_client.cancel_docking()
                self.server._stop_bag_record()
                self._stop_direct_cmd()
                self._cancel_requested.clear()
                self.server._sync_idle_or_charging_state()
                return

            self._cancel_requested.set()
            self.server._set_state(self.RobotState.CANCELLING)
            self.server.navigator.cancelTask()
            docking_client = getattr(self.server, 'docking_client', None)
            if docking_client:
                docking_client.cancel_docking()
            self.server._stop_bag_record()
            self._stop_direct_cmd()

    def emergency_stop(self):
        with self._task_result_lock:
            if not self._task_result or self._task_result.get("status") != "RUNNING":
                return False
            self._task_result.update({
                "status": "INTERRUPTED",
                "reason_code": "EMERGENCY_STOP",
                "reason": "Emergency stop was pressed during navigation.",
                "finished_at": time.time(),
                "acknowledged": not bool(self._task_result.get("task_id")),
            })
            self._persist_task_result(self._task_result)
        logger.error("急停中断导航任务：%s", self._task_result.get("attempt_id"))
        threading.Thread(target=self.cancel, name="EmergencyStopCancel", daemon=True).start()
        return True

    def _claim_task(self, task_context=None):
        with self._lifecycle_lock:
            if self.active.is_set():
                return False
            with self._task_result_lock:
                attempt_id = (task_context or {}).get('attempt_id')
                if attempt_id and any(
                        r.get('attempt_id') == attempt_id for r in
                        self._request_history + self._pending_task_results + [self._task_result or {}]):
                    return False
                if self._task_result and not self._task_result.get("acknowledged", True):
                    if self._task_result.get("attempt_id"):
                        self._pending_task_results.append(dict(self._task_result))
                    else:
                        logger.warning(
                            "丢弃无法确认的任务结果（缺少 attempt_id）: status=%s task_id=%s",
                            self._task_result.get("status"), self._task_result.get("task_id"))
                self._task_result = dict(task_context or {})
                self._task_result.update({
                    "status": "RUNNING",
                    "started_at": time.time(),
                    "finished_at": None,
                    "reason_code": None,
                    "reason": None,
                    "acknowledged": not bool((task_context or {}).get("task_id")),
                })
                self._persist_task_result(self._task_result)
            self._cancel_requested.clear()
            self._navigation_failure = None
            with self._recovery_lock:
                self._recovery_status = {'level': 0, 'state': 'idle'}
            release_dock_guard = getattr(self.server, '_release_startup_dock_guard', None)
            if release_dock_guard is not None:
                release_dock_guard()
            self.active.set()
            self.server._set_state(self.RobotState.NAVIGATING)
            return True

    def _dispatch_nav2_action(self, action, velocity_owner='controller'):
        """Return None when cancel won the race, otherwise the action result."""
        with self._lifecycle_lock:
            if self._cancel_requested.is_set():
                return None
        self._velocity_owner = velocity_owner
        result = action()
        if not result:
            self._velocity_owner = 'idle'
        with self._lifecycle_lock:
            canceled_during_dispatch = self._cancel_requested.is_set()
        if canceled_during_dispatch:
            self.navigator.cancelTask()
            return None
        return result

    def _start_task(self, mode, data, task_context=None):
        if not self._claim_task(task_context):
            return False
        self.nav_thread = threading.Thread(
            target=self.run_navigation_task,
            args=(mode, data, task_context),
            name=f"NavigationTask-{mode.lower()}",
        )
        self.nav_thread.start()
        return True

    def run_navigation_task(self, mode, data, task_context=None):
        server = self.server
        RobotState = self.RobotState
        TaskResult = self.TaskResult

        self.active.set()
        server._set_navigation_phase("nav2")
        nav_result = self.TaskResult.FAILED
        if mode == 'WAYPOINTS':
            raw_waypoints = (
                data.get('waypoints') or data.get('pose') or []
                if isinstance(data, dict) else data
            )
            self._set_last_queue_summary({
                'total': len(raw_waypoints) if isinstance(raw_waypoints, (list, tuple)) else 0,
                'completed': [],
                'failed': [],
                'skipped': [],
                'status': 'running',
            })
        try:
            if self._cancel_requested.is_set():
                nav_result = self.TaskResult.CANCELED
                return
            server._start_bag_record(task_label=f"nav_{mode.lower()}")
            if mode == 'SINGLE' and data.get('revisit') is True:
                # 补访先验证新路径，不在同一位置对已确认无路的点重复整轮脱困。
                deadline = time.monotonic() + 30.0
                ready = self._wait_recovery_data_ready(deadline)
                if ready != self.TaskResult.SUCCEEDED:
                    nav_result = ready
                    return
                try:
                    path_available = self._recovery_target_has_path(
                        float(data['x']), float(data['y']), float(data.get('theta', 0.0)), deadline)
                except TimeoutError as error:
                    if self._navigation_failure is None:
                        self._set_navigation_failure('NAV2_DATA_UNAVAILABLE', str(error))
                    nav_result = (self.TaskResult.CANCELED if self._recovery_canceled()
                                  else self.TaskResult.FAILED)
                    return
                if self._recovery_canceled():
                    nav_result = self.TaskResult.CANCELED
                    return
                if not path_available:
                    self._set_navigation_failure(
                        'GOAL_UNREACHABLE', 'Revisit still has no path on healthy, refreshed navigation data.')
                    return
            was_charging = (server._get_state() == self.RobotState.CHARGING)
            final_queue_goal = None
            final_queue_waypoint = None
            if not server._ensure_undocked():
                nav_result = (
                    self.TaskResult.CANCELED
                    if self._cancel_requested.is_set()
                    else self.TaskResult.FAILED
                )
                return
            if self._cancel_requested.is_set():
                nav_result = self.TaskResult.CANCELED
                return

            if was_charging:
                server._move_clear_of_dock()

            if server._get_internal_state_value() == self.RobotState.LEAVING_CHARGER.value:
                server._set_state(self.RobotState.NAVIGATING)

            if mode == 'SINGLE':
                require_goal_yaw = bool(data.get('require_goal_yaw', True))

                def _wait_nav_result():
                    baseline_pose = server.navigator.getCurrentPose()
                    baseline_time = time.monotonic()
                    stall_reported = False
                    while not server.navigator.isTaskComplete():
                        if server._get_state() == self.RobotState.CANCELLING:
                            return None
                        if not server._recover_from_pose_drift("single_navigation_runtime"):
                            return self.TaskResult.FAILED
                        if server._get_state() == self.RobotState.CANCELLING:
                            return None
                        pose = server.navigator.getCurrentPose()
                        baseline_pose, baseline_time, still_sec = navigation_stall_elapsed(
                            baseline_pose, baseline_time, pose, time.monotonic())
                        distance = math.hypot(
                            pose[0] - float(data['x']), pose[1] - float(data['y']))
                        if not stall_reported and still_sec >= NAV_DIAGNOSTIC_STALL_SEC:
                            stall_reported = True
                            try:
                                with server._scan_lock:
                                    scan = server._last_scan
                                    scan_age = (time.monotonic() - server._last_scan_monotonic
                                                if scan is not None else None)
                                valid_ranges = (
                                    [r for r in scan.ranges if math.isfinite(r) and
                                     scan.range_min <= r <= scan.range_max]
                                    if scan is not None else [])
                                motion = server._get_motion_snapshot()
                                localization = server._get_localization_status()
                                bag_path = server._start_bag_record(
                                    task_label="diag_navigation_stall", diagnostic=True)
                                logger.warning(
                                    "Navigation stall: task=%s attempt=%s goal=%s "
                                    "pose=(%.3f,%.3f,%.3f) distance=%.3f still=%.1fs "
                                    "motion=%s scan_age=%s scan_valid=%d scan_min=%s "
                                    "localization=%s bag=%s",
                                    (task_context or {}).get('task_point_name'),
                                    (task_context or {}).get('attempt_id'),
                                    data, pose[0], pose[1], pose[2], distance,
                                    still_sec, motion, scan_age, len(valid_ranges),
                                    min(valid_ranges) if valid_ranges else None,
                                    localization, bag_path)
                            except Exception:
                                logger.exception("Navigation stall diagnostic failed")
                        time.sleep(0.5)
                    return server.navigator.getResult()

                nav_result = self.TaskResult.FAILED
                max_attempts = 1 if getattr(server, 'layered_recovery_enabled', False) else 2
                goal_theta_nav = server._normalize_angle(float(data.get('theta', 0.0)))
                for attempt in range(1, max_attempts + 1):
                    cx, cy, _ = server.navigator.getCurrentPose()
                    if server.single_approach_bearing_enabled and attempt == 1:
                        nav_yaw = server._approach_bearing(
                            cx, cy, float(data['x']), float(data['y']), goal_theta_nav)
                        logger.info(
                            "Single navigation phase-1 to XY: (%.2f, %.2f) nav_yaw=%.3f (target_theta=%.3f)",
                            float(data['x']), float(data['y']), nav_yaw, goal_theta_nav)
                    else:
                        nav_yaw = goal_theta_nav
                    accepted = self._dispatch_nav2_action(
                        lambda: server.navigator.goToPoseByPoint(
                            float(data['x']), float(data['y']), nav_yaw))
                    if accepted is None:
                        nav_result = self.TaskResult.CANCELED
                        return
                    if not accepted:
                        logger.warning(
                            "Single navigation goal was rejected by Nav2 (attempt %d/%d)",
                            attempt, max_attempts)
                        continue
                    ret = (
                        self._wait_navigation_with_recovery(
                            float(data['x']), float(data['y']), nav_yaw)
                        if getattr(server, 'layered_recovery_enabled', False)
                        else _wait_nav_result())
                    if ret is None:
                        nav_result = self.TaskResult.CANCELED
                        return
                    nav_result = ret
                    if nav_result == self.TaskResult.SUCCEEDED:
                        break
                    if nav_result == self.TaskResult.FAILED and attempt < max_attempts:
                        logger.warning(
                            "Single navigation failed after drift recovery (attempt %d/%d), retrying current goal.",
                            attempt, max_attempts)
            else:
                prepared_waypoints = self._prepare_queue_waypoints(data)
                if not prepared_waypoints:
                    logger.info("Queue navigation skipped because all waypoints are already within %.2f m of the current pose.",
                                server.queue_start_skip_distance)
                    nav_result = self.TaskResult.SUCCEEDED
                else:
                    final_queue_waypoint = prepared_waypoints[-1]
                    final_queue_goal = self._queue_goal_tuple(final_queue_waypoint)
                    nav_result = self._run_queue_waypoints_sequentially(prepared_waypoints)

            if (
                mode == 'SINGLE' and
                nav_result == self.TaskResult.SUCCEEDED and
                server.post_goal_refine_enabled and
                server._get_state() != self.RobotState.CANCELLING
            ):
                server._set_navigation_phase("finalize")
                try:
                    x_now, y_now, theta_now = server.navigator.getCurrentPose()
                    goal_dist = server._distance_xy(
                        x_now, y_now, float(data['x']), float(data['y']))
                    if goal_dist > 0.80:
                        logger.error(
                            "Single navigation reported success but robot is %.2f m from goal; treating as failure.",
                            goal_dist)
                        nav_result = self.TaskResult.FAILED
                    else:
                        goal_theta = server._normalize_angle(float(data.get('theta', 0.0)))
                        finalize_result = self._finalize_single_goal_pose(
                            float(data['x']),
                            float(data['y']),
                            goal_theta, require_yaw=require_goal_yaw)
                        if finalize_result != self.TaskResult.SUCCEEDED:
                            x_now, y_now, theta_now = server.navigator.getCurrentPose()
                            goal_dist = server._distance_xy(
                                x_now, y_now, float(data['x']), float(data['y']))
                            yaw_error = abs(server._normalize_angle(goal_theta - float(theta_now)))
                            accept_distance = getattr(
                                server,
                                "single_final_accept_distance",
                                server.single_final_refine_distance)
                            logger.error(
                                "Single goal finalize failed (%s): dist=%.3f m yaw=%.3f rad "
                                "(tol %.3f m / %.3f rad)",
                                finalize_result,
                                goal_dist,
                                yaw_error,
                                accept_distance,
                                server.single_final_yaw_tolerance)
                            nav_result = (self.TaskResult.CANCELED if finalize_result == self.TaskResult.CANCELED
                                          else self.TaskResult.FAILED)
                except Exception as e:
                    logger.warning("Post-success distance validation failed: %s", e)
                    self._set_navigation_failure('FINALIZE_ERROR', str(e))
                    nav_result = self.TaskResult.FAILED

            if server._get_state() == self.RobotState.CANCELLING:
                nav_result = self.TaskResult.CANCELED

            if (
                mode == 'SINGLE' and
                nav_result == self.TaskResult.SUCCEEDED and
                server._get_state() != self.RobotState.CANCELLING
            ):
                goal_theta = server._normalize_angle(float(data.get('theta', 0.0)))
                if not self._single_goal_pose_ready_for_self_localization(
                        float(data['x']), float(data['y']), goal_theta,
                        require_yaw=require_goal_yaw):
                    logger.error(
                        "Single goal self-localization blocked because final pose is outside tolerance.")
                    nav_result = self.TaskResult.FAILED
                else:
                    localized = (
                        server._post_goal_self_localize_after_single_goal(
                            float(data['x']), float(data['y']), goal_theta,
                            tag=data.get('tag'))
                        if require_goal_yaw else True)
                    if localized is False:
                        if server._get_state() == self.RobotState.CANCELLING:
                            nav_result = self.TaskResult.CANCELED
                        else:
                            logger.error(
                                "Single goal self-localization failed; "
                                "final pose validation did not pass.")
                            nav_result = self.TaskResult.FAILED
                    elif localized is not True:
                        if server._get_state() == self.RobotState.CANCELLING:
                            nav_result = self.TaskResult.CANCELED
                        else:
                            logger.warning(
                                "Single goal self-localization skipped or rolled back safely; "
                                "keeping navigation result as succeeded.")

            if (
                mode != 'SINGLE' and
                nav_result == self.TaskResult.SUCCEEDED and
                final_queue_waypoint is not None and
                not server.queue_segment_finalize_enabled and
                server.post_goal_refine_enabled and
                server._get_state() != self.RobotState.CANCELLING
            ):
                self._maybe_refine_queue_final_waypoint(final_queue_waypoint)

            if (
                mode != 'SINGLE' and
                nav_result == self.TaskResult.SUCCEEDED and
                isinstance(data, dict) and
                isinstance(data.get('home_pose'), dict) and
                server._get_state() != self.RobotState.CANCELLING
            ):
                logger.info("Queue navigation finished; continuing directly into automatic charging.")
                nav_result = self._complete_go_home_docking(data['home_pose'])

            if nav_result == self.TaskResult.FAILED and server._get_state() != self.RobotState.CANCELLING:
                logger.error("Navigation failed; returning to IDLE because robot is stopped.")
                server._set_state(self.RobotState.IDLE)
                return
        except PoseUnavailableError as error:
            self._set_navigation_failure('NAV2_DATA_UNAVAILABLE', str(error))
            self._cancel_queue_nav_and_wait('pose_unavailable', timeout_sec=3.0)
            self._stop_direct_cmd()
            nav_result = self.TaskResult.FAILED
        except Exception as e:
            logger.exception("Nav task error: %s", e)
            nav_result = (
                self.TaskResult.CANCELED
                if self._cancel_requested.is_set() or
                server._get_state() == self.RobotState.CANCELLING
                else self.TaskResult.FAILED
            )
            server._set_state(self.RobotState.IDLE)
        finally:
            with self._lifecycle_lock:
                if mode == 'WAYPOINTS':
                    summary = self._get_last_queue_summary()
                    if summary is not None:
                        if nav_result == self.TaskResult.CANCELED:
                            summary['status'] = 'canceled'
                        elif nav_result != self.TaskResult.SUCCEEDED:
                            summary['status'] = 'failed'
                        elif summary.get('skipped'):
                            summary['status'] = 'partial_succeeded'
                        else:
                            summary['status'] = 'succeeded'
                        self._set_last_queue_summary(summary)
                server._record_navigation_finished(nav_result, mode=mode)
                self._finish_task_result(nav_result, mode, task_context)
                server._stop_bag_record()
                server._sync_idle_or_charging_state()
                self._cancel_requested.clear()
                self.active.clear()

    def run_go_home_task(self, pose: dict, task_context=None):
        server = self.server
        result = self.TaskResult.FAILED
        self._go_home_failure = None
        self._home_task_deadline = time.monotonic() + float(
            (task_context or {}).get('max_duration_sec', 600.0))
        self.active.set()
        try:
            if self._cancel_requested.is_set():
                result = self.TaskResult.CANCELED
                return
            server._start_bag_record(task_label="go_home")
            if not server._ensure_undocked():
                self._go_home_failure = (
                    "LEAVE_CHARGER_FAILED", "Robot could not leave the charger.")
                server._set_state(self.RobotState.IDLE)
                return
            if self._cancel_requested.is_set():
                result = self.TaskResult.CANCELED
                return
            if time.monotonic() >= self._home_task_deadline:
                self._go_home_failure = ('RETURN_HOME_TIMEOUT', 'Return-home budget expired during undocking.')
                return
            result = self._complete_go_home_docking(pose)
            if result != self.TaskResult.SUCCEEDED and result != self.TaskResult.CANCELED:
                server._set_state(self.RobotState.IDLE)
        except PoseUnavailableError as error:
            self._go_home_failure = ('NAV2_DATA_UNAVAILABLE', str(error))
            self._cancel_queue_nav_and_wait('home_pose_unavailable', timeout_sec=3.0)
            self._stop_direct_cmd()
        except Exception as e:
            logger.exception("GoHome task error: %s", e)
            self._go_home_failure = ("RETURN_HOME_EXCEPTION", str(e))
            server._set_state(self.RobotState.IDLE)
        finally:
            with self._lifecycle_lock:
                if self._cancel_requested.is_set():
                    result = self.TaskResult.CANCELED
                self._finish_task_result(result, "GO_HOME", task_context)
                server._record_navigation_finished(result, mode="GO_HOME")
                server._stop_bag_record()
                if server._get_internal_state_value() != self.RobotState.CHARGING.value:
                    server._sync_idle_or_charging_state()
                self._cancel_requested.clear()
                self.active.clear()

    def _load_task_result(self):
        if not self._task_result_path:
            return None
        try:
            with open(self._task_result_path, "r", encoding="utf-8") as result_file:
                data = json.load(result_file)
            if not isinstance(data, dict):
                return None
            pending = data.pop("_pending_task_results", [])
            history = data.pop('_request_history', [])
            if isinstance(history, list):
                self._request_history = [r for r in history if isinstance(r, dict)][-256:]
            if isinstance(pending, list):
                kept = []
                dropped = 0
                for record in pending:
                    if not isinstance(record, dict) or record.get("acknowledged", True):
                        continue
                    if not record.get("attempt_id"):
                        dropped += 1
                        continue
                    kept.append(record)
                self._pending_task_results = kept
                self._dropped_unackable_pending = dropped
            return data
        except FileNotFoundError:
            return None
        except (OSError, json.JSONDecodeError) as error:
            logger.error("Unable to load persisted navigation task result: %s", error)
            return None

    def _persist_task_result(self, result):
        if result and result.get('attempt_id'):
            self._request_history = [r for r in self._request_history
                                     if r.get('attempt_id') != result['attempt_id']]
            self._request_history.append(dict(result))
            self._request_history = self._request_history[-256:]
        if not self._task_result_path:
            return
        directory = os.path.dirname(self._task_result_path)
        os.makedirs(directory, exist_ok=True)
        fd, temp_path = tempfile.mkstemp(prefix=".navigation_task_result_", dir=directory)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as result_file:
                json.dump({
                    **result,
                    "_pending_task_results": self._pending_task_results,
                    '_request_history': self._request_history,
                }, result_file, ensure_ascii=False)
                result_file.flush()
                os.fsync(result_file.fileno())
            os.replace(temp_path, self._task_result_path)
        finally:
            if os.path.exists(temp_path):
                os.unlink(temp_path)

    def _finish_task_result(self, result, mode, task_context=None):
        result_name = result.name if hasattr(result, "name") else str(result)
        status = {"SUCCEEDED": "SUCCEEDED", "CANCELED": "CANCELED"}.get(
            result_name, "FAILED")
        with self._task_result_lock:
            if self._task_result and self._task_result.get("reason_code") == "EMERGENCY_STOP":
                return
            record = dict(self._task_result or {})
            if task_context:
                record.update(task_context)
            failure = (getattr(self, "_go_home_failure", None)
                       if mode == "GO_HOME" and status == "FAILED" else None)
            if status == 'FAILED' and failure is None:
                failure = self._navigation_failure
            record.update({
                "status": status,
                "reason_code": None if status == "SUCCEEDED" else (
                    "TASK_CANCELED" if status == "CANCELED" else
                    failure[0] if failure else "NAVIGATION_FAILED"),
                "reason": None if status == "SUCCEEDED" else (
                    "Task was canceled." if status == "CANCELED" else
                    failure[1] if failure else
                    f"{mode} task finished with result {result_name}."),
                "finished_at": time.time(),
                "acknowledged": not bool(record.get("task_id")),
            })
            self._task_result = record
            self._persist_task_result(record)

    def get_task_result(self, attempt_id=None):
        with self._task_result_lock:
            if attempt_id:
                records = self._request_history + self._pending_task_results + [self._task_result or {}]
                return next((dict(r) for r in reversed(records)
                             if r.get('attempt_id') == attempt_id), None)
            return dict(self._task_result) if self._task_result else None

    def request_replay(self, data, task_kind):
        """同一尝试只执行一次，参数冲突直接拒绝。"""
        attempt_id = data.get('attempt_id')
        if not attempt_id:
            return None
        record = self.get_task_result(attempt_id)
        if not record:
            return None
        if record.get('status') == 'CANCELED' and 'request_pose' not in record:
            return {'status': 'error', 'accepted': False, 'error_code': 'TASK_CANCELED',
                    'error': 'This attempt was canceled before acceptance.'}, 409
        if (record.get('task_kind') != task_kind or
                record.get('task_id') != data.get('task_id') or
                record.get('task_point_index') != data.get('task_point_index') or
                record.get('task_point_name') != data.get('task_point_name') or
                record.get('request_pose') != data.get('pose')):
            return {'status': 'error', 'error_code': 'ATTEMPT_CONFLICT',
                    'error': 'attempt_id already belongs to another request.'}, 409
        return {'status': 'success', 'accepted': True, 'duplicate': True,
                'task_result': record}, 200

    def cancel_attempt(self, attempt_id):
        """只取消指定尝试；提前到达的取消记录阻止迟到请求启动。"""
        with self._lifecycle_lock:
            record = self.get_task_result(attempt_id)
            if record is None:
                with self._task_result_lock:
                    self._request_history.append({
                        'attempt_id': attempt_id, 'status': 'CANCELED',
                        'reason_code': 'TASK_CANCELED', 'acknowledged': True})
                    self._request_history = self._request_history[-256:]
                    self._persist_task_result(self._task_result or {})
                return
            if record.get('status') == 'RUNNING' and (
                    self._task_result or {}).get('attempt_id') == attempt_id:
                self.cancel()

    def _set_navigation_failure(self, code, reason):
        self._navigation_failure = (code, reason)
        diagnostics = self.health_snapshot()
        processes = []
        # 只在故障时查看可见进程，避免把 DDS 图中暂时消失误报为进程退出。
        for pid in os.listdir('/proc'):
            if not pid.isdigit():
                continue
            try:
                executable = os.path.basename(os.readlink('/proc/' + pid + '/exe'))
                if executable in {'controller_server', 'planner_server', 'bt_navigator',
                                  'behavior_server', 'component_container_isolated',
                                  'component_container'}:
                    processes.append({'pid': int(pid), 'executable': executable})
            except OSError:
                continue
        diagnostics['nav2_processes_visible'] = processes
        with self._task_result_lock:
            if self._task_result:
                self._task_result['diagnostics'] = diagnostics
        logger.error('%s: %s diagnostics=%s', code, reason, diagnostics)

    def health_snapshot(self):
        """只读采集故障证据，不用图发现结果推断进程是否退出。"""
        now = time.monotonic()
        snapshot = {'recovery': self.recovery_snapshot(), 'sampled_at': time.time()}
        snapshot['last_nav2_fault'] = getattr(self.server, '_last_nav2_fault', None)
        snapshot['nav2_data'] = self.server._nav2_data_monitor.snapshot()
        with self._scan_lock:
            received = getattr(self.server, '_last_scan_monotonic', 0.0)
            scan = self._last_scan
            snapshot['scan_age_sec'] = round(now - received, 3) if received else None
            snapshot['obstacle_signature'] = obstacle_signature(scan)
            snapshot['motion_safety'] = dict(getattr(self.server, '_motion_safety_status', {}))
        odom_received = getattr(self.server, '_latest_odom_time', 0.0)
        snapshot['odom_age_sec'] = round(now - odom_received, 3) if odom_received else None

        def message_age(message):
            stamp = getattr(getattr(message, 'header', None), 'stamp', None)
            if stamp is None:
                return None
            seconds = stamp.sec + stamp.nanosec * 1e-9
            return round(time.time() - seconds, 3) if seconds > 0 else None

        snapshot['scan_message_age_sec'] = message_age(scan)
        snapshot['odom_message_age_sec'] = message_age(getattr(self.server, '_latest_odom', None))
        try:
            snapshot['load_average'] = os.getloadavg()
            snapshot['disk_free_bytes'] = shutil.disk_usage(
                getattr(self.server, 'state_dir_path', None) or '/tmp').free
            with open('/proc/meminfo', encoding='ascii') as memory_file:
                snapshot['memory_available_kb'] = next(
                    int(line.split()[1]) for line in memory_file if line.startswith('MemAvailable:'))
        except (OSError, StopIteration):
            pass
        try:
            snapshot['localization'] = self.server._get_localization_status()
            snapshot['motion'] = self.server._get_motion_snapshot()
            snapshot['nav2_nodes_visible'] = sorted(
                set(self.navigator.get_node_names()) &
                {'controller_server', 'planner_server', 'bt_navigator', 'behavior_server'})
        except (AttributeError, RuntimeError):
            pass
        return snapshot

    def continuation_snapshot(self):
        """仅在旧动作结束、反馈静止且导航数据健康时允许调度下一段。"""
        result = self.get_task_result() or {}
        if result.get('reason_code') == 'EMERGENCY_STOP':
            return {'ready': False, 'reason': 'emergency_stop_requires_reset'}
        if not self.request_allowed() or self._recovery_canceled():
            return {'ready': False, 'reason': 'previous_task_active'}
        docking = getattr(self.server, 'docking_client', None)
        if docking is not None and not docking.can_yield_motion():
            return {'ready': False, 'reason': 'docking_active_or_status_stale'}
        motion = self.server._get_motion_snapshot()
        if (motion['motion_action_active'] or motion['cmd_vel_active'] or
                not self.navigator.isTaskComplete()):
            return {'ready': False, 'reason': 'previous_motion_active'}
        healthy, reason = self._recovery_health()
        if not healthy:
            return {'ready': False, 'reason': reason}
        odom = self.server._latest_odom
        velocity = odom.twist.twist
        values = (velocity.linear.x, velocity.linear.y, velocity.angular.z)
        if (not all(math.isfinite(value) for value in values) or
                abs(values[0]) > 0.02 or abs(values[1]) > 0.02 or abs(values[2]) > 0.05):
            return {'ready': False, 'reason': 'odometry_not_stationary'}
        return {'ready': True, 'reason': ''}

    def recovery_snapshot(self):
        with self._recovery_lock:
            return dict(self._recovery_status)

    def _recovery_event(self, level, state, reason):
        snapshot = {'level': level, 'state': state, 'reason': reason,
                    'updated_at': time.time()}
        with self._recovery_lock:
            self._recovery_status = snapshot
        log = logger.info if state == 'completed' else logger.warning
        log('NAVIGATION_RECOVERY %s', snapshot)

    def _recovery_canceled(self):
        return (self._cancel_requested.is_set() or
                self._get_state() == self.RobotState.CANCELLING)

    def _recovery_health(self, motion=False):
        """普通导航检查数据可用性，脱困运动另用更严格的扫描要求。"""
        ok, reason = self.server._check_navigation_pose_health(require_good=False)
        if not ok:
            return False, reason
        max_age = (self.queue_stuck_backup_sensor_max_age if motion
                   else self.queue_stuck_scan_max_age)
        pose = self._get_latest_odom_pose(max_age=max_age)
        if pose is None or not all(math.isfinite(v) for v in pose):
            return False, 'odom_unavailable_or_stale'
        with self._scan_lock:
            scan = self._last_scan
            age = time.monotonic() - self._last_scan_monotonic
        if scan is None or age > max_age or age < 0:
            return False, 'scan_unavailable_or_stale'
        stamp = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        if not -0.05 <= time.time() - stamp <= max_age:
            return False, 'scan_message_stale'
        valid = sum(math.isfinite(v) and scan.range_min <= v <= scan.range_max
                    for v in scan.ranges)
        if not scan.ranges or valid == 0:
            return False, 'scan_unusable'
        if motion and (len(scan.ranges) < 100 or
                       abs(scan.angle_increment) * (len(scan.ranges) - 1) < 6.0 or valid < 100):
            return False, 'scan_incomplete_or_sparse'
        depth_error = self.server._depth_obstacle_error()
        if depth_error:
            return False, depth_error
        return self.server._nav2_pipeline_health()

    def _recovery_spin_health(self, angle=-2.0 * math.pi):
        """旋转须有完整且新鲜的观测，不能把后方无效回波当作空闲。"""
        healthy, reason = self._recovery_health(motion=True)
        if not healthy:
            return False, reason
        with self._scan_lock:
            scan = self._last_scan
        if scan is None:
            return False, 'scan_unavailable'
        if not rotation_scan_is_safe(scan, angle):
            return False, 'rotation_observation_unknown'
        return True, ''

    def _spin_action(self, **kwargs):
        return self._dispatch_nav2_action(
            lambda: self.navigator.spin(**kwargs), velocity_owner='recovery')

    def _clockwise_recovery_scan(self, deadline):
        """分四段顺时针探测一整圈，使用里程计累计转角验证实际完成。"""
        healthy, reason = self._recovery_spin_health()
        if not healthy:
            self._recovery_event(1, 'spin_skipped', reason)
            return self.TaskResult.FAILED
        anchor = self._get_latest_odom_pose(max_age=0.35)
        if anchor is None:
            return self.TaskResult.FAILED
        previous_yaw = anchor[2]
        traveled = 0.0
        try:
            for segment in range(4):
                if self._recovery_canceled():
                    return self.TaskResult.CANCELED
                healthy, reason = self._recovery_spin_health(-math.pi / 2.0)
                if not healthy:
                    self._recovery_event(1, 'spin_blocked', reason)
                    return self.TaskResult.FAILED
                allowance = int(min(30.0, deadline - time.monotonic() - 4.0))
                if allowance < 1:
                    self._recovery_event(1, 'spin_incomplete', 'recovery_budget_exhausted')
                    return self.TaskResult.FAILED
                self._recovery_event(1, 'spinning_clockwise', f'segment={segment + 1}/4')
                segment_start = traveled
                accepted = self._spin_action(
                    spin_dist=-math.pi / 2.0, time_allowance=allowance)
                if accepted is None:
                    return self.TaskResult.CANCELED
                if not accepted:
                    return self.TaskResult.FAILED
                until = min(deadline - 4.0, time.monotonic() + allowance)
                while time.monotonic() < until:
                    if self._recovery_canceled():
                        return self.TaskResult.CANCELED
                    healthy, reason = self._recovery_spin_health(-0.30)
                    if not healthy:
                        self._recovery_event(1, 'spin_blocked', reason)
                        return self.TaskResult.FAILED
                    pose = self._get_latest_odom_pose(max_age=0.35)
                    if pose is None or not all(math.isfinite(value) for value in pose):
                        return self.TaskResult.FAILED
                    traveled -= self._normalize_angle(pose[2] - previous_yaw)
                    previous_yaw = pose[2]
                    if (math.hypot(pose[0] - anchor[0], pose[1] - anchor[1]) > 0.05 or
                            traveled < segment_start - 0.05):
                        self._recovery_event(1, 'spin_blocked', 'unexpected_translation_or_direction')
                        return self.TaskResult.FAILED
                    if self.navigator.isTaskComplete():
                        if (self.navigator.getResult() != self.TaskResult.SUCCEEDED or
                                traveled - segment_start < math.pi / 2.0 - 0.05):
                            self._recovery_event(1, 'spin_incomplete', 'spin_action_or_angle_incomplete')
                            return self.TaskResult.FAILED
                        break
                    time.sleep(0.1)
                else:
                    self._recovery_event(1, 'spin_incomplete', 'spin_timeout')
                    return self.TaskResult.FAILED
                self._stop_direct_cmd()
                with self._scan_lock:
                    generation = self._scan_generation
                if not self._wait_for_new_queue_scan(generation, timeout=1.0):
                    self._recovery_event(1, 'spin_incomplete', 'no_new_scan_after_spin')
                    return self.TaskResult.FAILED
            if self._recovery_canceled():
                return self.TaskResult.CANCELED
            if traveled < 2.0 * math.pi - 0.08:
                self._recovery_event(1, 'spin_incomplete', 'full_turn_not_verified')
                return self.TaskResult.FAILED
            self._recovery_event(1, 'spin_completed', f'clockwise_radians={traveled:.3f}')
            return self.TaskResult.SUCCEEDED
        finally:
            stopped = self._cancel_queue_nav_and_wait('clockwise_scan_stop', timeout_sec=3.0)
            self._stop_direct_cmd()
            if not stopped:
                self._set_navigation_failure('NAV2_CANCEL_TIMEOUT', 'Clockwise scan action did not stop.')
                raise TimeoutError('Clockwise scan action did not stop')

    def _wait_navigation_attempt(self, deadline):
        try:
            return self._wait_navigation_attempt_impl(deadline)
        except PoseUnavailableError:
            self._stop_direct_cmd()
            return self.TaskResult.FAILED, 'data_unavailable'

    def _wait_navigation_attempt_impl(self, deadline):
        self._recovery_blocked_motion = None
        baseline = self.navigator.getCurrentPose()
        baseline_time = time.monotonic()
        visited = set()
        advanced_at = baseline_time
        area_anchor = baseline
        blocked_since = None
        while True:
            if self._recovery_canceled():
                return self.TaskResult.CANCELED, 'canceled'
            if deadline is not None and time.monotonic() >= deadline:
                return self.TaskResult.FAILED, 'recovery_budget_exhausted'
            healthy, reason = self._recovery_health()
            if not healthy:
                self._recovery_event(0, 'waiting_data', reason)
                return self.TaskResult.FAILED, 'data_unavailable'
            if self.navigator.isTaskComplete():
                return self.navigator.getResult(), 'nav2_result'
            pose = self.navigator.getCurrentPose()
            if not all(math.isfinite(value) for value in pose):
                return self.TaskResult.FAILED, 'data_unavailable'
            now = time.monotonic()
            with self._scan_lock:
                safety = dict(getattr(self.server, '_motion_safety_status', {}))
            if safety.get('blocked') and 0.0 <= now - safety.get('received', 0.0) <= 0.6:
                reason = safety.get('reason', '')
                if 'stale' in reason or 'unavailable' in reason:
                    return self.TaskResult.FAILED, 'data_unavailable'
                if blocked_since is None:
                    blocked_since = now
                elif now - blocked_since >= 2.0:
                    self._recovery_blocked_motion = safety
                    return self.TaskResult.FAILED, 'motion_blocked'
            else:
                blocked_since = None
            if math.hypot(pose[0] - area_anchor[0], pose[1] - area_anchor[1]) >= 1.0:
                # 只识别局部振荡，正常沿旧走廊返程不能因经过已访问区域而被中断。
                visited.clear()
                area_anchor = pose
            cell = (math.floor(pose[0] / 0.15), math.floor(pose[1] / 0.15))
            if cell not in visited:
                visited.add(cell)
                advanced_at = now
            baseline, baseline_time, stalled = navigation_stall_elapsed(
                baseline, baseline_time, pose, now)
            # 与控制器共用平移窗口；起步转向也只能占用这一次窗口。
            stall_limit = NAV_DIAGNOSTIC_STALL_SEC
            if stalled >= stall_limit or now - advanced_at >= max(40.0, NAV_DIAGNOSTIC_STALL_SEC):
                return self.TaskResult.FAILED, 'stalled'
            time.sleep(0.2)

    def _wait_recovery_data_ready(self, deadline, after=None):
        """消费节点、地图和原始数据连续稳定后才继续，停等不扣障碍尝试次数。"""
        stable_since = None
        reason = 'navigation_data_unavailable'
        while time.monotonic() < deadline:
            if self._recovery_canceled():
                return self.TaskResult.CANCELED
            healthy, reason = self._recovery_health()
            if healthy:
                try:
                    self.navigator.getCurrentPose()
                except PoseUnavailableError:
                    healthy, reason = False, 'map_pose_unavailable'
            if healthy:
                healthy, reason = self.server._nav2_pipeline_health(after=after)
            now = time.monotonic()
            if healthy:
                if stable_since is None:
                    stable_since = now
                elif now - stable_since >= 1.0:
                    return self.TaskResult.SUCCEEDED
            else:
                stable_since = None
            self._stop_direct_cmd()
            time.sleep(0.2)
        self._set_navigation_failure('NAV2_DATA_UNAVAILABLE', reason)
        return self.TaskResult.FAILED

    def _recovery_local_exit(self, x, y, theta, deadline):
        """RPP 走经双段规划及当前观测验证的中间点，不盲退或直发前进速度。"""
        if self._recovery_canceled() or deadline - time.monotonic() < 15.0:
            return False
        healthy, _ = self._recovery_health()
        if not healthy or bool(getattr(self.server, '_docking_collision_bypass_active', False)):
            return False
        with self._scan_lock:
            scan = self._last_scan
        if scan is None:
            return False
        origin = self.navigator.getCurrentPose()
        odom_origin = self._get_latest_odom_pose(max_age=0.35)
        if odom_origin is None or not all(math.isfinite(v) for v in odom_origin):
            return False
        c, s = math.cos(origin[2]), math.sin(origin[2])

        def pose_message(px, py, yaw):
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = self.navigator.get_clock().now().to_msg()
            pose.pose.position.x, pose.pose.position.y = float(px), float(py)
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            return pose

        for forward, lateral in ((0.7, 0.25), (0.7, -0.25), (1.0, 0.5), (1.0, -0.5),
                                 (1.4, 0.65), (1.4, -0.65), (1.7, 0.75), (1.7, -0.75)):
            if deadline - time.monotonic() < 15.0 or self._recovery_canceled():
                return False
            healthy, _ = self._recovery_health()
            with self._scan_lock:
                scan = self._last_scan
                scan_age = time.monotonic() - self._last_scan_monotonic
            if not healthy or scan is None or not 0.0 <= scan_age <= 0.35:
                return False
            ex, ey = origin[0] + c * forward - s * lateral, origin[1] + s * forward + c * lateral
            key = (round(ex / 0.25), round(ey / 0.25))
            if key in self._recovery_tried_exits or not self._map_bounds_contains(ex, ey):
                continue
            yaw = origin[2] + math.atan2(lateral, forward)
            entry = pose_message(*origin)
            exit_pose = pose_message(ex, ey, yaw)
            path = self.navigator.getPath(entry, exit_pose, planner_id='GridBased', use_start=True)
            if not path or not path.poses or len(path.poses) > 120:
                continue
            local_poses = [(0.0, 0.0, 0.0)]
            for index, point in enumerate(path.poses):
                px, py = point.pose.position.x - origin[0], point.pose.position.y - origin[1]
                if index + 1 < len(path.poses):
                    following = path.poses[index + 1].pose.position
                    heading = math.atan2(following.y - point.pose.position.y, following.x - point.pose.position.x)
                else:
                    heading = yaw
                point.pose.orientation.z, point.pose.orientation.w = math.sin(heading / 2), math.cos(heading / 2)
                local_poses.append((c * px + s * py, -s * px + c * py,
                                    self._normalize_angle(heading - origin[2])))
            # 停车区比底盘前缘更长，候选路径须同时满足它，避免有路却持续被拦停。
            length = sum(math.hypot(b[0] - a[0], b[1] - a[1])
                         for a, b in zip(local_poses, local_poses[1:]))
            if length > 2.5:
                continue
            if (not scan_pose_sweep_is_safe(scan, local_poses, forward_only=True, require_observation=False) or
                    not scan_pose_sweep_is_safe(scan, local_poses, front=0.75, forward_only=True, require_observation=False)):
                continue
            onward = self.navigator.getPath(
                exit_pose, pose_message(x, y, theta), planner_id='GridBased', use_start=True)
            healthy, _ = self._recovery_health()
            if not onward or not onward.poses or not healthy or self._recovery_canceled():
                continue
            actual = self.navigator.getCurrentPose()
            if (math.hypot(actual[0] - origin[0], actual[1] - origin[1]) > 0.05 or
                    abs(self._normalize_angle(actual[2] - origin[2])) > 0.10):
                return False
            if deadline - time.monotonic() < 5.0:
                return False
            with self._scan_lock:
                current_scan = self._last_scan
                scan_age = time.monotonic() - self._last_scan_monotonic
            if current_scan is None or not 0.0 <= scan_age <= 0.35:
                return False
            stamp = current_scan.header.stamp.sec + current_scan.header.stamp.nanosec * 1e-9
            if not -0.05 <= time.time() - stamp <= 0.35:
                return False
            if (not scan_pose_sweep_is_safe(current_scan, local_poses, forward_only=True, require_observation=False) or
                    not scan_pose_sweep_is_safe(current_scan, local_poses, front=0.75, forward_only=True, require_observation=False)):
                continue
            self._recovery_event(2, 'local_exit', f'waypoint=({ex:.2f},{ey:.2f})')
            accepted = self._dispatch_nav2_action(lambda: self.navigator.followPath(
                path, controller_id='FollowPath', goal_checker_id='position_goal_checker'))
            result = self.TaskResult.FAILED
            try:
                if accepted:
                    self._recovery_tried_exits.add(key)
                    result, _ = self._wait_navigation_attempt(min(deadline, time.monotonic() + 25.0))
            finally:
                stopped = self._cancel_queue_nav_and_wait('local_exit_handoff', timeout_sec=3.0)
                self._stop_direct_cmd()
                if not stopped:
                    self._set_navigation_failure('NAV2_CANCEL_TIMEOUT', 'Local exit action did not stop.')
                    raise TimeoutError('Local exit action did not stop')
            actual = self.navigator.getCurrentPose()
            odom_actual = self._get_latest_odom_pose(max_age=0.35)
            healthy, _ = self._recovery_health()
            if not healthy or odom_actual is None or not all(math.isfinite(v) for v in odom_actual):
                return False
            moved = math.hypot(odom_actual[0] - odom_origin[0], odom_actual[1] - odom_origin[1])
            if self._recovery_canceled() or result == self.TaskResult.CANCELED:
                return False
            if (result == self.TaskResult.SUCCEEDED and moved >= 0.12) or moved >= 0.25:
                self._recovery_event(2, 'local_exit_progress', f'odom_displacement={moved:.3f}')
                return True
            if (math.hypot(actual[0] - origin[0], actual[1] - origin[1]) > 0.05 or
                    abs(self._normalize_angle(actual[2] - origin[2])) > 0.10):
                # 已改变起点但尚未脱离时，交回外层从新位姿重规划，不能复用旧路径。
                return False
            # 当前候选没有带来实际位移，取消确认后继续检查另一个方向。
        return False

    def _wait_navigation_with_recovery(self, x, y, theta, deadline=None, behavior_tree=None):
        """系统异常先等待消费链，只有有效数据上的持续受阻才允许放弃点位。"""
        with self.navigator.operation_budget(deadline, self._recovery_canceled):
            result, cause = self._wait_navigation_attempt(deadline)
        recovery_deadline = time.monotonic() + 180.0
        deadline = min(deadline, recovery_deadline) if deadline is not None else recovery_deadline
        with self.navigator.operation_budget(deadline, self._recovery_canceled):
            return self._run_navigation_recovery(x, y, theta, result, cause, deadline, behavior_tree)

    def _wait_retrace_stop(self, deadline):
        """交接前用新鲜里程计确认车体已经停稳。"""
        previous, stable_since = None, time.monotonic()
        while time.monotonic() < deadline:
            self._publish_direct_cmd()
            pose = self._get_latest_odom_pose(max_age=0.35)
            if pose is None:
                return False
            now = time.monotonic()
            if (previous is None or math.hypot(pose[0] - previous[0], pose[1] - previous[1]) > 0.003 or
                    abs(self._normalize_angle(pose[2] - previous[2])) > 0.01):
                previous, stable_since = pose, now
            elif now - stable_since >= 0.3:
                return True
            time.sleep(0.05)
        return False

    def _recovery_retrace(self, x, y, deadline):
        """普通导航沿近期直行轨迹回退，停稳后小角度转向再交回规划。"""
        if (self._recovery_canceled() or deadline - time.monotonic() < 12.0 or
                bool(getattr(self.server, '_docking_collision_bypass_active', False))):
            return False
        trail = getattr(self.server, '_retrace_trail', None)
        if trail is None:
            return False
        with self.server._odom_lock:
            corridor = trail.corridor(time.monotonic())
        if corridor is None or not self._recovery_health()[0]:
            return False
        if not self._cancel_queue_nav_and_wait('retrace_handoff', timeout_sec=3.0):
            raise TimeoutError('Previous action did not stop before retrace')
        # 两个节点各自保存轨迹，预留独立取样和控制权心跳的差异。
        distance = min(0.25, corridor[1] - 0.02)
        if distance < 0.10:
            return False
        self._recovery_event(2, 'retrace_backup', f'distance={distance:.3f}')
        backup_deadline = min(deadline, time.monotonic() + 10.0)
        moved = 0.0
        try:
            while time.monotonic() < backup_deadline:
                if (self._recovery_canceled() or not self._recovery_health()[0] or
                        bool(getattr(self.server, '_docking_collision_bypass_active', False))):
                    return False
                pose = self._get_latest_odom_pose(max_age=0.35)
                moved = retrace_progress(corridor, pose) if pose is not None else None
                if moved is None:
                    return False
                if moved >= distance:
                    break
                self._publish_direct_cmd(-0.05, 0.0, velocity_owner='escape')
                time.sleep(0.1)
            else:
                return False
        finally:
            self._stop_direct_cmd()
            if not self._wait_retrace_stop(min(deadline, time.monotonic() + 2.0)):
                raise TimeoutError('Retrace did not stop before turn')
        origin = self._get_latest_odom_pose(max_age=0.35)
        if origin is None or self._recovery_canceled():
            return False
        map_pose = self.navigator.getCurrentPose()
        side = math.copysign(1.0, -(x - map_pose[0]) * math.sin(map_pose[2]) +
                             (y - map_pose[1]) * math.cos(map_pose[2]))
        for angle in (side * 0.45, -side * 0.45):
            with self._scan_lock:
                scan = self._last_scan
            if not rotation_scan_is_safe(scan, angle, require_observation=False):
                continue
            self._recovery_event(2, 'retrace_turn', f'angle={angle:.3f}')
            turn_deadline = min(deadline, time.monotonic() + 6.0)
            try:
                while time.monotonic() < turn_deadline:
                    if self._recovery_canceled() or not self._recovery_health()[0]:
                        return False
                    pose = self._get_latest_odom_pose(max_age=0.35)
                    if pose is None:
                        return False
                    remaining = self._normalize_angle(origin[2] + angle - pose[2])
                    if abs(remaining) <= 0.05:
                        break
                    with self._scan_lock:
                        scan = self._last_scan
                    if not rotation_scan_is_safe(scan, remaining, require_observation=False):
                        break
                    self._publish_direct_cmd(0.0, math.copysign(0.15, remaining))
                    time.sleep(0.1)
            finally:
                self._stop_direct_cmd()
                if not self._wait_retrace_stop(min(deadline, time.monotonic() + 2.0)):
                    raise TimeoutError('Retrace turn did not stop before replanning')
            break
        if self._recovery_canceled():
            return False
        self._recovery_event(2, 'retrace_replan', f'odom_backward={moved:.3f}')
        return True

    def _run_navigation_recovery(self, x, y, theta, result, cause, deadline, behavior_tree):
        blocked_attempts = 0
        retrace_attempted = False
        blocked_since = None
        blocked_kind = None
        blocked_pose = None
        self._recovery_tried_exits.clear()
        kind = 'data'
        try:
            while result != self.TaskResult.SUCCEEDED and time.monotonic() < deadline:
                try:
                    if result == self.TaskResult.CANCELED or self._recovery_canceled():
                        return self.TaskResult.CANCELED
                    if not self._cancel_queue_nav_and_wait('layered_recovery', timeout_sec=3.0):
                        self._set_navigation_failure('NAV2_CANCEL_TIMEOUT', 'Previous action did not stop.')
                        return self.TaskResult.FAILED
                    self._stop_direct_cmd()
                    kind = ('data' if cause in {'data_unavailable', 'health_failed', 'health_recovered'} else
                            'path' if cause == 'no_global_path' else
                            'system' if cause in {'nav2_rejected', 'local_exit_completed'} else self.server._nav2_failure_kind())
                    if cause == 'motion_blocked' or (cause == 'stalled' and kind == 'system'):
                        kind = 'obstacle'
                    with self._scan_lock:
                        safety = dict(getattr(self.server, '_motion_safety_status', {}))
                    if safety.get('blocked') and 0 <= time.monotonic() - safety.get('received', 0) <= 1.0:
                        reason = safety.get('reason', '')
                        if 'stale' in reason or 'unavailable' in reason:
                            kind = 'data'
                        elif 'emergency' in reason or 'bumper' in reason:
                            self._set_navigation_failure('EMERGENCY_STOP', reason)
                            return self.TaskResult.FAILED
                        elif kind != 'data':
                            kind = 'obstacle'
                    if kind not in {'obstacle', 'path'}:
                        self._recovery_event(0, 'waiting_data' if kind == 'data' else 'waiting_system', cause)
                    if kind == 'data':
                        # 中断前后的定位修正不能被当作真实位移来清除受阻记录。
                        blocked_pose = None
                    ready = self._wait_recovery_data_ready(deadline)
                    if ready != self.TaskResult.SUCCEEDED:
                        return ready
                    pose = self.navigator.getCurrentPose()
                    if blocked_pose is None:
                        blocked_pose = pose
                    moved = math.hypot(pose[0] - blocked_pose[0], pose[1] - blocked_pose[1])
                    if moved >= 0.25:
                        blocked_attempts, blocked_since = 0, None
                        blocked_pose = pose
                    if kind in {'obstacle', 'path'}:
                        if blocked_kind != kind:
                            blocked_attempts, blocked_since = 0, None
                        blocked_kind = kind
                        blocked_attempts += 1
                        if blocked_since is None:
                            blocked_since = time.monotonic()
                        if kind == 'obstacle' and not retrace_attempted:
                            retrace_attempted = True
                            if self._recovery_retrace(x, y, deadline):
                                blocked_pose = self.navigator.getCurrentPose()
                                self._recovery_blocked_motion = None
                                cause = 'local_exit_completed'
                                continue
                        if blocked_attempts >= 2 and self._recovery_local_exit(x, y, theta, deadline):
                            blocked_attempts, blocked_since = 0, None
                            blocked_pose = self.navigator.getCurrentPose()
                            cause = 'local_exit_completed'
                            continue
                        if blocked_attempts >= 4 and time.monotonic() - blocked_since >= 20.0:
                            path_available = self._recovery_target_has_path(x, y, theta, deadline)
                            if not path_available or (kind == 'obstacle' and self._recovery_obstacle_present()):
                                code = 'NAV2_SYSTEM_ERROR' if path_available else 'GOAL_UNREACHABLE'
                                self._set_navigation_failure(code,
                                    'A global path exists but no safe forward recovery was executable.'
                                    if path_available else 'Target has no path on healthy navigation data.')
                                self._recovery_event(5, 'waiting_revisit', code)
                                return self.TaskResult.FAILED
                            blocked_attempts, blocked_since = 0, None
                            self._recovery_event(0, 'obstacle_cleared', 'retry_current_target')
                        self._recovery_event(blocked_attempts, 'recovering', kind)
                        spin_result = self.TaskResult.FAILED
                        if blocked_attempts == 1:
                            spin_result = self._clockwise_recovery_scan(deadline)
                            if spin_result == self.TaskResult.CANCELED:
                                return spin_result
                        # 保持当前目标，给行人离开和地图射线清除留下时间，不在停车瞬间判无路。
                        wait_until = min(deadline, time.monotonic() + min(15.0, 5.0 * blocked_attempts))
                        data_failed = False
                        obstacle_cleared = False
                        clear_samples = 0
                        scan_generation = -1
                        while time.monotonic() < wait_until:
                            if self._recovery_canceled():
                                return self.TaskResult.CANCELED
                            healthy, _ = self._recovery_health()
                            if not healthy:
                                data_failed = True
                                break
                            if kind == 'obstacle':
                                with self._scan_lock:
                                    generation = self._scan_generation
                                if generation != scan_generation:
                                    scan_generation = generation
                                    clear_samples = 0 if self._recovery_obstacle_present() else clear_samples + 1
                                if clear_samples >= 3:
                                    obstacle_cleared = True
                                    self._recovery_event(0, 'obstacle_cleared', 'retry_current_target')
                                    break
                            self._stop_direct_cmd()
                            time.sleep(0.2)
                        if data_failed:
                            cause = 'data_unavailable'
                            continue
                        if (not obstacle_cleared and spin_result != self.TaskResult.SUCCEEDED and
                                not self._recovery_target_has_path(x, y, theta, deadline)):
                            for clear_attempt in range(3):
                                try:
                                    self.navigator.clearAllCostmaps()
                                    break
                                except TimeoutError:
                                    if clear_attempt == 2:
                                        self._set_navigation_failure('COSTMAP_REFRESH_TIMEOUT', 'Costmap clear timed out.')
                                        raise
                                    if self._recovery_canceled():
                                        return self.TaskResult.CANCELED
                                    time.sleep(0.5)
                            cleared_at = time.monotonic()
                            ready = self._wait_recovery_data_ready(deadline, after=cleared_at)
                            if ready != self.TaskResult.SUCCEEDED:
                                return ready
                        if kind == 'obstacle' and self._recovery_obstacle_present():
                            # 清图和前方空闲都不能证明受阻的转向已可执行。
                            self._recovery_event(blocked_attempts, 'waiting_obstacle', 'blocked_motion_unchanged')
                            continue
                    if self._recovery_canceled():
                        return self.TaskResult.CANCELED
                    if time.monotonic() >= deadline:
                        break
                    if not self._recovery_target_has_path(x, y, theta, deadline):
                        # 服务超时由异常路径处理，只有有效地图上的空路径才进入无路分支。
                        cause = 'no_global_path'
                        continue
                    accepted = self._dispatch_nav2_action(
                        lambda: self.navigator.goToPoseByPoint(
                            x, y, theta, **({'behavior_tree': behavior_tree} if behavior_tree else {})))
                    if accepted is None:
                        return self.TaskResult.CANCELED
                    if not accepted:
                        cause = 'nav2_rejected'
                        continue
                    result, cause = self._wait_navigation_attempt(deadline)
                except PoseUnavailableError:
                    # 位姿中断不构成障碍变化，保留计数并回到数据等待。
                    result, cause = self.TaskResult.FAILED, 'data_unavailable'
                    blocked_pose = None
                    self._stop_direct_cmd()
                    time.sleep(0.2)
            if result == self.TaskResult.SUCCEEDED:
                self._recovery_event(blocked_attempts, 'recovered', 'navigation_succeeded')
                return result
        except TimeoutError as error:
            if self._navigation_failure is None:
                self._set_navigation_failure('NAV2_DATA_UNAVAILABLE', str(error))
            logger.warning('导航数据等待暂未完成：%s', error)
        except Exception as error:
            self._set_navigation_failure('RECOVERY_ERROR', str(error))
            logger.exception('Navigation recovery failed')
        finally:
            if not self._cancel_queue_nav_and_wait('recovery_handoff', timeout_sec=3.0):
                self._set_navigation_failure('NAV2_CANCEL_TIMEOUT', 'Navigation action did not stop.')
                return self.TaskResult.CANCELED if self._recovery_canceled() else self.TaskResult.FAILED
            self._stop_direct_cmd()
        if self._recovery_canceled():
            return self.TaskResult.CANCELED
        if self._navigation_failure is None:
            # 预算耗尽不构成目标不可达证据，调度应等待或重试当前点。
            self._set_navigation_failure('NAV2_DATA_UNAVAILABLE' if kind == 'data' else 'NAV2_SYSTEM_ERROR',
                                         'Navigation did not obtain a valid blocked-target decision before its budget expired.')
        return self.TaskResult.FAILED

    def _recovery_target_has_path(self, x, y, theta, deadline):
        """瞬时规划超时只停车重试，不把通信延迟当成无路并触发脱困运动。"""
        for attempt in range(3):
            stable = 0
            health_deadline = min(deadline, time.monotonic() + 10.0)
            with self._scan_lock:
                generation = self._scan_generation
            while time.monotonic() < health_deadline:
                if self._recovery_canceled():
                    return False
                healthy, reason = self._recovery_health()
                stable = stable + 1 if healthy else 0
                if stable >= 2:
                    break
                time.sleep(0.2)
            else:
                self._set_navigation_failure(
                    'NAVIGATION_HEALTH_UNAVAILABLE', 'Data did not stabilize before replanning.')
                raise TimeoutError('Navigation data did not stabilize before replanning')
            if not self._wait_for_new_queue_scan(generation, timeout=min(
                    1.0, max(0.0, deadline - time.monotonic()))):
                self._set_navigation_failure('SCAN_REFRESH_TIMEOUT', 'No new scan before replanning.')
                raise TimeoutError('No new scan before replanning')
            if deadline - time.monotonic() < 3.0:
                self._set_navigation_failure(
                    'RECOVERY_EXHAUSTED', 'Navigation recovery budget exhausted before replanning.')
                raise TimeoutError('Navigation recovery budget exhausted before replanning')
            try:
                path_available = self._queue_target_has_path(x, y, theta)
                healthy, reason = self._recovery_health()
                if not healthy:
                    self._set_navigation_failure('NAV2_DATA_UNAVAILABLE', reason)
                    raise TimeoutError('Navigation data became unavailable while planning')
                return path_available
            except TimeoutError as error:
                self._stop_direct_cmd()
                self._recovery_event(
                    self.recovery_snapshot().get('level', 0), 'waiting_planner', str(error))
                if self._recovery_canceled():
                    return False
                if not self._cancel_queue_nav_and_wait('recovery_planner_timeout', timeout_sec=3.0):
                    self._set_navigation_failure('NAV2_CANCEL_TIMEOUT', 'Previous planning action did not stop.')
                    raise TimeoutError('Previous planning action did not stop') from error
                if attempt == 2:
                    self._set_navigation_failure('PLANNER_TIMEOUT', str(error))
                    raise
                logger.warning('规划请求暂时超时，停车后重试 %d/2：%s', attempt + 1, error)
                time.sleep(0.5)

    def get_pending_task_results(self):
        with self._task_result_lock:
            return [dict(record) for record in self._pending_task_results]

    def acknowledge_task_result(self, attempt_id):
        with self._task_result_lock:
            if self._task_result and self._task_result.get("attempt_id") == attempt_id:
                self._task_result["acknowledged"] = True
            else:
                index = next((
                    i for i, record in enumerate(self._pending_task_results)
                    if record.get("attempt_id") == attempt_id), None)
                if index is None:
                    return False
                del self._pending_task_results[index]
            self._persist_task_result(self._task_result)
            return True

    def _notify_charge_confirmed_localization(self, home_pose):
        """Notify localization that a mechanically confirmed dock pose exists.

        The task manager owns charging workflow only.  Localization backends may
        optionally use this event as an absolute landmark, but failure is
        deliberately non-fatal because physical charging has already succeeded.
        """
        keeper = getattr(self.server, '_set_docking_pose_restore', None)
        if callable(keeper):
            keeper(False)
        hook = getattr(self.server, '_on_docking_charge_confirmed', None)
        if not callable(hook):
            return
        try:
            if not hook(home_pose):
                logger.warning(
                    'Charging succeeded, but post-dock localization re-anchor did not complete.')
        except Exception as error:
            logger.exception(
                'Charging succeeded, but post-dock localization hook failed: %s', error)

    def _complete_go_home_docking(self, pose):
        """旧版返航：先到桩前，再独立计时完成视觉对齐与倒车接触。"""
        server = self.server
        local_frame_held = False
        docking_controller_stopped = False
        try:
            nav_result = self._prepare_home_docking_pose(pose)
            if nav_result == self.TaskResult.CANCELED:
                return nav_result
            if nav_result != self.TaskResult.SUCCEEDED:
                logger.error("Go-home navigation failed: %s", nav_result)
                if getattr(self, '_go_home_failure', None) is None:
                    self._go_home_failure = self._navigation_failure or (
                        "RETURN_HOME_NAVIGATION_FAILED",
                        "Robot did not reach the docking approach pose.")
                return nav_result
            if not server.docking_client:
                logger.error("Docking client is unavailable after go-home navigation.")
                self._go_home_failure = (
                    "DOCKING_CLIENT_UNAVAILABLE", "Docking controller is unavailable.")
                return self.TaskResult.FAILED

            laser_fallback_enabled = bool(getattr(
                server, 'home_dock_laser_fallback_enabled', False))

            server._set_state(self.RobotState.DOCKING)
            begin_local = getattr(server, '_begin_docking_localization', None)
            if callable(begin_local):
                if not begin_local():
                    self._go_home_failure = (
                        "DOCKING_LOCALIZATION_FAILED",
                        "Docking localization could not start.")
                    return self.TaskResult.FAILED
                local_frame_held = True
            if getattr(self, '_home_task_deadline', float('inf')) - time.monotonic() < 12.0:
                self._go_home_failure = ('RETURN_HOME_TIMEOUT', 'Insufficient time to start docking safely.')
                return self.TaskResult.FAILED
            server._set_docking_collision_bypass(True, "go_home_dock_backin")
            dock_started_at = time.monotonic()
            if not server.docking_client.start_docking():
                logger.error("Failed to start ArUco docking; check calibration_confirmed.")
                self._go_home_failure = (
                    "DOCKING_START_FAILED",
                    "Docking controller rejected the start request.")
                return self.TaskResult.FAILED

            t0 = time.monotonic()
            docking_started = False
            last_docking_status = None
            stale_charging_logged = False
            active_states = {
                "SEARCH_ARUCO", "VISUAL_APPROACH", "ODOM_APPROACH",
                "TURN_TO_DOCK",
                "BACK_IN_CONTACT", "CONTACT_CREEP", "RETRY_FORWARD",
                "TURN_TO_MARKER",
            }
            dock_deadline = min(t0 + self.home_dock_final_timeout,
                                getattr(self, '_home_task_deadline', float('inf')))
            while time.monotonic() < dock_deadline:
                if self._cancel_requested.is_set():
                    return self.TaskResult.CANCELED
                docking_status = server.docking_client.get_status()
                if docking_status in active_states:
                    docking_started = True
                    last_docking_status = docking_status
                    if docking_status in {
                            "SEARCH_ARUCO", "VISUAL_APPROACH",
                            "ODOM_APPROACH", "TURN_TO_DOCK"}:
                        remember = getattr(
                            server, '_refresh_docking_pose_snapshot', None)
                        if callable(remember):
                            remember()
                contact_since = getattr(server, '_charge_contact_since', None)
                contact_edge = (
                    docking_started and callable(contact_since) and
                    contact_since(dock_started_at))
                live_contact = False
                is_active = getattr(server, '_is_charge_signal_active', None)
                if callable(is_active):
                    live_contact = bool(is_active())
                if docking_started and (
                        contact_edge or
                        (docking_status == "CHARGING" and live_contact)):
                    if docking_status in active_states and server.docking_client:
                        server.docking_client.cancel_docking()
                    server._set_state(self.RobotState.CHARGING)
                    self._notify_charge_confirmed_localization(pose)
                    return self.TaskResult.SUCCEEDED
                elif docking_status == "CHARGING" and docking_started:
                    logger.warning(
                        "Ignoring CHARGING status without live charge signal.")
                elif docking_status == "CHARGING" and not stale_charging_logged:
                    logger.warning(
                        "Ignoring stale CHARGING status until this docking attempt enters DOCKING.")
                    stale_charging_logged = True
                if docking_status == "FAILED" and docking_started:
                    logger.error("Docking failed after go-home pose alignment.")
                    if last_docking_status == "SEARCH_ARUCO":
                        if laser_fallback_enabled:
                            if not server.docking_client.cancel_docking():
                                self._go_home_failure = (
                                    "DOCKING_CANCEL_FAILED",
                                    "Docking controller did not stop before blind fallback.")
                                return self.TaskResult.FAILED
                            docking_controller_stopped = True
                            self._stop_direct_cmd()
                            fallback_result = self._run_laser_dock_fallback(pose)
                            if fallback_result == 'charging':
                                server._set_state(self.RobotState.CHARGING)
                                self._notify_charge_confirmed_localization(pose)
                                return self.TaskResult.SUCCEEDED
                            if fallback_result == 'canceled':
                                return self.TaskResult.CANCELED
                            self._go_home_failure = (
                                "DOCK_LASER_FALLBACK_FAILED",
                                "ArUco search and measured laser docking fallback both failed.")
                        else:
                            self._go_home_failure = (
                                "DOCK_ARUCO_SEARCH_TIMEOUT",
                                "Charging dock marker was not found before the search timeout.")
                    else:
                        self._go_home_failure = (
                            "DOCKING_FAILED",
                            f"Docking failed during {last_docking_status or 'UNKNOWN'}.")
                    return self.TaskResult.FAILED
                time.sleep(0.1)

            server.docking_client.cancel_docking()
            logger.error("ArUco docking did not reach CHARGING within timeout.")
            self._go_home_failure = (
                "DOCKING_TIMEOUT",
                "Docking did not confirm charging before the timeout.")
            return self.TaskResult.FAILED
        finally:
            try:
                if (server._get_state() == self.RobotState.DOCKING and
                        server.docking_client and not docking_controller_stopped):
                    if not server.docking_client.cancel_docking():
                        self._go_home_failure = ('DOCKING_CANCEL_FAILED', 'Docking controller did not stop.')
                self._stop_direct_cmd()
                if local_frame_held:
                    server._end_docking_localization()
            finally:
                server._set_docking_collision_bypass(False, "go_home_finished")




    def _prepare_queue_waypoints(self, queue_request):
        if isinstance(queue_request, dict):
            raw_waypoints = queue_request.get('waypoints') or queue_request.get('pose') or []
            home_pose = queue_request.get('home_pose')
        else:
            raw_waypoints = queue_request
            home_pose = None

        if not raw_waypoints:
            return []

        current_x, current_y, current_theta = self.navigator.getCurrentPose()
        home_x = home_y = home_theta = None
        if isinstance(home_pose, dict):
            try:
                home_x = float(home_pose['x'])
                home_y = float(home_pose['y'])
                home_theta = self._normalize_angle(float(home_pose.get('theta', 0.0)))
            except (KeyError, TypeError, ValueError):
                logger.warning("Ignoring malformed home_pose in queue request: %s", home_pose)
                home_x = home_y = home_theta = None

        prepared = []
        skipped_home = []
        for waypoint in raw_waypoints:
            if isinstance(waypoint, dict):
                x = float(waypoint['x'])
                y = float(waypoint['y'])
                theta = self._normalize_angle(float(waypoint.get('theta', 0.0)))
                tag = waypoint.get('tag')
            else:
                x, y, theta = waypoint
                x = float(x)
                y = float(y)
                theta = self._normalize_angle(float(theta))
                tag = None

            if self._is_home_tag(tag):
                if home_x is None:
                    home_x = x
                    home_y = y
                    home_theta = theta
                skipped_home.append(f"{tag}@({x:.2f}, {y:.2f})")
                continue

            if home_x is not None and self._distance_xy(x, y, home_x, home_y) <= self.queue_departure_min_distance:
                skipped_home.append(f"home_pose@({x:.2f}, {y:.2f})")
                continue

            prepared.append({'x': x, 'y': y, 'theta': theta, 'tag': tag})

        if skipped_home:
            logger.info("Dropping home waypoint(s) from queue request: %s", ", ".join(skipped_home))

        matching_indices = []
        for idx, waypoint in enumerate(prepared):
            dist = self._distance_xy(current_x, current_y, waypoint['x'], waypoint['y'])
            if dist <= self.queue_start_skip_distance:
                matching_indices.append((idx, dist, waypoint.get('tag')))

        if matching_indices:
            closest_idx, closest_dist, closest_tag = min(matching_indices, key=lambda item: item[1])
            if len(prepared) == 1:
                logger.info(
                    "Queue navigation skipped because the only waypoint is already at the robot: %s (d=%.2f)",
                    closest_tag or "__unnamed__", closest_dist
                )
                return []

            if closest_idx > 0 or closest_idx == len(prepared) - 1:
                prepared = prepared[closest_idx + 1:] + prepared[:closest_idx]
                logger.info(
                    "Rotating queue to start after current waypoint %s at index %d (d=%.2f); remaining=%d",
                    closest_tag or "__unnamed__", closest_idx, closest_dist, len(prepared)
                )

        skipped = []
        while prepared:
            first_wp = prepared[0]
            dist = self._distance_xy(current_x, current_y, first_wp['x'], first_wp['y'])
            if dist > self.queue_start_skip_distance:
                break
            skipped.append((first_wp['x'], first_wp['y'], dist))
            prepared.pop(0)

        if skipped:
            logger.info(
                "Skipping %d leading queue waypoint(s) already near the robot: %s",
                len(skipped),
                ", ".join(f"({x:.2f}, {y:.2f}, d={d:.2f})" for x, y, d in skipped)
            )

        if not prepared:
            return []

        near_home = False
        if home_x is not None:
            home_dist = self._distance_xy(current_x, current_y, home_x, home_y)
            home_yaw_error = abs(self._normalize_angle(current_theta - home_theta)) if home_theta is not None else 0.0
            near_home = (
                home_dist <= self.queue_home_proximity_distance and
                home_yaw_error <= self.queue_home_yaw_tolerance
            )
            if home_dist <= self.queue_home_proximity_distance and not near_home:
                logger.info(
                    "Queue departure waypoint skipped near home because heading differs: "
                    "dist=%.2f m, yaw_error=%.2f rad",
                    home_dist, home_yaw_error
                )
        if near_home and self.queue_departure_enabled:
            exit_heading = self._normalize_angle(home_theta + math.pi) if home_theta is not None else current_theta
            exit_x = current_x + math.cos(exit_heading) * self.queue_departure_distance
            exit_y = current_y + math.sin(exit_heading) * self.queue_departure_distance
            first_heading = self._segment_heading(current_x, current_y, prepared[0]['x'], prepared[0]['y'], exit_heading)
            first_dist = self._distance_xy(current_x, current_y, prepared[0]['x'], prepared[0]['y'])
            needs_departure = (
                abs(self._normalize_angle(first_heading - exit_heading)) > 0.35 or
                first_dist > self.queue_departure_distance + 0.05
            )
            if needs_departure:
                prepared.insert(0, {
                    'x': exit_x,
                    'y': exit_y,
                    'theta': exit_heading,
                    'tag': '__queue_departure__',
                })
                logger.info(
                    "Inserted queue departure waypoint near home pose: current=(%.2f, %.2f, %.2f), exit=(%.2f, %.2f, %.2f)",
                    current_x, current_y, current_theta, exit_x, exit_y, exit_heading
                )
        elif near_home:
            logger.info("Queue departure waypoint disabled near home; starting directly toward first real waypoint.")

        # Each tag's stored yaw is part of its task pose and completion check.
        # Route heading may guide travel, but must not replace that required yaw.
        return prepared

    def _queue_goal_tuple(self, waypoint):
        return (
            float(waypoint['x']),
            float(waypoint['y']),
            float(waypoint['theta']),
        )

    def _is_home_landing_waypoint(self, idx, total, waypoint=None, tag=None):
        if idx != total:
            return False
        if isinstance(waypoint, dict):
            if waypoint.get('home_landing'):
                return True
            tag = waypoint.get('tag', tag)
        return str(tag or '').strip().lower() in {'__home_landing__', 'tag0', 'tag_0'}

    def _maybe_refine_queue_final_waypoint(self, waypoint):
        if waypoint.get('skip_final_refine') or self._is_home_landing_waypoint(
                1, 1, waypoint=waypoint):
            logger.info(
                "Queue final %s accepted as home landing; skip queue final pose refinement.",
                waypoint.get('dock_tag') or waypoint.get('tag') or 'home_landing')
            return

        self._set_navigation_phase("finalize")
        self._maybe_refine_queue_final_pose(self._queue_goal_tuple(waypoint))

    def _maybe_refine_queue_final_pose(self, final_goal):
        if not final_goal:
            return

        target_x, target_y, target_theta = final_goal
        current_x, current_y, current_theta = self.navigator.getCurrentPose()
        dist_error = self._distance_xy(current_x, current_y, target_x, target_y)
        yaw_error = abs(self._normalize_angle(target_theta - current_theta))

        if dist_error <= self.queue_final_refine_distance and yaw_error <= self.queue_final_refine_yaw_error:
            logger.info(
                "Skipping queue final pose refinement because final error is already small: "
                "dist=%.3f m, yaw=%.3f rad",
                dist_error, yaw_error
            )
            return

        logger.info(
            "Queue final pose refinement triggered: current=(%.2f, %.2f, %.2f), "
            "target=(%.2f, %.2f, %.2f), error=(%.3f m, %.3f rad)",
            current_x, current_y, current_theta,
            target_x, target_y, target_theta,
            dist_error, yaw_error
        )
        accepted = self._dispatch_nav2_action(
            lambda: self.navigator.goToPoseByPoint(
                target_x, target_y, target_theta))
        if accepted is None:
            return
        if not accepted:
            logger.warning("Queue final pose refinement goal was rejected by Nav2")
            return

        while not self.navigator.isTaskComplete():
            if self._get_state() == self.RobotState.CANCELLING:
                return
            time.sleep(0.5)

        refine_result = self.navigator.getResult()
        logger.info("Queue final pose refinement finished: %s", refine_result)
        if refine_result != self.TaskResult.SUCCEEDED:
            logger.warning("Queue final pose refinement did not succeed: %s", refine_result)

    def _single_goal_pose_ready_for_self_localization(
            self, target_x, target_y, target_theta, require_yaw=True):
        try:
            x_now, y_now, theta_now = self.navigator.getCurrentPose()
        except Exception as e:
            logger.warning("Single goal self-localization guard failed to read pose: %s", e)
            return False

        dist = self._distance_xy(float(x_now), float(y_now), float(target_x), float(target_y))
        yaw = abs(self._normalize_angle(float(target_theta) - float(theta_now)))
        accept_distance = getattr(
            self, "single_final_accept_distance", self.single_final_refine_distance)
        ready = (
            dist <= accept_distance and
            (not require_yaw or yaw <= self.single_final_yaw_tolerance)
        )
        if ready:
            logger.info(
                "Single goal self-localization guard passed: dist=%.3f m yaw=%.3f rad",
                dist, yaw)
        else:
            logger.warning(
                "Single goal self-localization skipped: final pose outside tolerance "
                "dist=%.3f m yaw=%.3f rad (tol %.3f m / %.3f rad)",
                dist,
                yaw,
                accept_distance,
                self.single_final_yaw_tolerance)
        return ready

    def _finalize_single_goal_pose(
            self, target_x, target_y, target_theta, require_yaw=True):
        """
        After Nav2 NavigateToPose succeeds, tighten XY first and then converge
        target yaw with low-rate cmd_vel. Nav2 Spin is disabled by default because
        its residual yaw can still exceed the tag completion tolerance.
        """
        deadline = time.monotonic() + max(8.0, float(self.single_final_refine_timeout))
        stable_since = None
        yaw_progress_error = None
        xy_no_progress = 0
        yaw_progress_time = time.monotonic()
        accept_distance = getattr(
            self, "single_final_accept_distance", self.single_final_refine_distance)
        yaw_align_distance = getattr(
            self, "single_final_yaw_align_distance", accept_distance)
        accept_distance = max(float(self.single_final_refine_distance), float(accept_distance))
        yaw_align_distance = max(float(accept_distance), float(yaw_align_distance))

        while time.monotonic() < deadline:
            if self._recovery_canceled():
                self._stop_direct_cmd()
                return self.TaskResult.CANCELED

            healthy, reason = self.server._check_navigation_pose_health(require_good=False)
            if not healthy:
                self._stop_direct_cmd()
                if not self._wait_direct_alignment_pose_health(
                        'finalize', timeout_sec=min(4.0, max(0.0, deadline - time.monotonic()))):
                    self._set_navigation_failure('FINALIZE_LOCALIZATION_UNAVAILABLE', reason)
                    return self.TaskResult.FAILED

            x_now, y_now, theta_now = self.navigator.getCurrentPose()
            dist_now = self._distance_xy(float(x_now), float(y_now), float(target_x), float(target_y))
            yaw_now = abs(self._normalize_angle(float(target_theta) - float(theta_now)))

            if dist_now > 0.80:
                logger.error(
                    "Single goal finalize aborted: robot %.3fm from target (> 0.80m)",
                    dist_now)
                return self.TaskResult.FAILED

            in_xy = dist_now <= accept_distance
            in_yaw = not require_yaw or yaw_now <= self.single_final_yaw_tolerance

            if in_xy and in_yaw:
                if stable_since is None:
                    stable_since = time.monotonic()
                elif time.monotonic() - stable_since >= SINGLE_FINAL_STABLE_HOLD_SEC:
                    logger.info(
                        "Single goal pose finalized: dist=%.3f m yaw=%.3f rad hold=%.1fs",
                        dist_now, yaw_now, SINGLE_FINAL_STABLE_HOLD_SEC)
                    return self.TaskResult.SUCCEEDED
                time.sleep(0.12)
                continue

            if (require_yaw and dist_now <= yaw_align_distance
                    and yaw_now > self.single_final_yaw_tolerance):
                if yaw_progress_error is None or yaw_now <= yaw_progress_error - 0.06:
                    yaw_progress_error = yaw_now
                    yaw_progress_time = time.monotonic()
                elif time.monotonic() - yaw_progress_time > 25.0:
                    logger.error(
                        "Single goal yaw alignment made no progress for 25s: "
                        "error=%.3f rad", yaw_now)
                    self._stop_direct_cmd()
                    return self.TaskResult.FAILED
                aligned = self._direct_align_yaw(
                    float(target_theta),
                    self.single_final_yaw_tolerance,
                    min(12.0, max(4.0, yaw_now / 0.05 + 4.0), max(0.0, deadline - time.monotonic())),
                    self.single_final_align_min_speed,
                    self.single_final_align_max_speed,
                    "Single goal slow yaw",
                    gain=self.single_final_direct_yaw_gain)
                x_check, y_check, theta_check = self.navigator.getCurrentPose()
                dist_check = self._distance_xy(
                    float(x_check), float(y_check), float(target_x), float(target_y))
                yaw_check = abs(self._normalize_angle(float(target_theta) - float(theta_check)))
                if (
                    dist_check <= accept_distance
                    and yaw_check <= self.single_final_yaw_tolerance
                    and aligned
                ):
                    logger.info(
                        "Single goal yaw aligned; verifying stable (x,y,yaw) hold: "
                        "dist=%.3f m yaw=%.3f rad",
                        dist_check, yaw_check)
                    self._stop_direct_cmd()
                    stable_since = time.monotonic()
                    time.sleep(0.12)
                    continue
                logger.warning(
                    "Single goal yaw alignment still outside tolerance: "
                    "dist=%.3f m yaw=%.3f rad aligned=%s (tol %.3f m / %.3f rad)",
                    dist_check,
                    yaw_check,
                    aligned,
                    accept_distance,
                    self.single_final_yaw_tolerance)
                time.sleep(0.12)
                continue

            stable_since = None

            if not in_xy:
                yaw_progress_error = None
                logger.info(
                    "Single goal XY tighten: dist=%.3f m -> Nav2 (%.2f, %.2f) target_yaw=%.3f",
                    dist_now, target_x, target_y, float(target_theta))
                with self.navigator.operation_budget(deadline, self._recovery_canceled):
                    accepted = self._dispatch_nav2_action(
                        lambda: self.navigator.goToPoseByPoint(
                            float(target_x), float(target_y), float(target_theta),
                            behavior_tree=self.precise_behavior_tree))
                if accepted is None:
                    return self.TaskResult.CANCELED
                if not accepted:
                    logger.warning("Single goal position-tighten goal rejected by Nav2")
                    self._set_navigation_failure(
                        'FINALIZE_NAVIGATION_FAILED', 'Precise XY navigation request rejected.')
                    return self.TaskResult.FAILED
                nav_wait = self._wait_precision_navigation(
                    "single_goal_xy_finalize",
                    target_x, target_y, target_theta, accept_distance, deadline)
                if nav_wait == self.TaskResult.CANCELED:
                    return self.TaskResult.CANCELED
                if nav_wait != self.TaskResult.SUCCEEDED:
                    self._stop_direct_cmd()
                    return self.TaskResult.FAILED
                if nav_wait == self.TaskResult.SUCCEEDED:
                    x_check, y_check, theta_check = self.navigator.getCurrentPose()
                    dist_check = self._distance_xy(
                        float(x_check), float(y_check), float(target_x), float(target_y))
                    yaw_check = abs(self._normalize_angle(float(target_theta) - float(theta_check)))
                    xy_no_progress = (
                        xy_no_progress + 1
                        if dist_check > accept_distance and dist_now - dist_check < 0.01
                        else 0)
                    if xy_no_progress >= 2:
                        self._set_navigation_failure(
                            'FINALIZE_NO_PROGRESS', 'Precise XY correction made no progress.')
                        self._stop_direct_cmd()
                        return self.TaskResult.FAILED
                    logger.info(
                        "Single goal finalized by Nav2 final-goal success: "
                        "dist=%.3f m yaw=%.3f rad (server tol %.3f m / %.3f rad)",
                        dist_check,
                        yaw_check,
                        accept_distance,
                        self.single_final_yaw_tolerance)
                    if (
                        dist_check <= accept_distance and
                        (not require_yaw or yaw_check <= self.single_final_yaw_tolerance)
                    ):
                        logger.info(
                            "Single goal Nav2 reached (x,y,yaw); verifying stable hold: "
                            "dist=%.3f m yaw=%.3f rad",
                            dist_check, yaw_check)
                        stable_since = time.monotonic()
                        time.sleep(0.12)
                        continue
                    logger.warning(
                        "Single goal Nav2 final-goal success is outside tolerance; "
                        "continuing finalize instead of accepting target pose.")
                time.sleep(0.15)
                continue

            if self.single_final_use_nav2_spin and yaw_now > max(
                    self.single_final_yaw_tolerance, SINGLE_FINAL_MIN_SPIN_DELTA):
                yaw_delta = self._normalize_angle(float(target_theta) - float(theta_now))
                spin_timeout = min(max(8.0, min(25.0, abs(yaw_delta) / 0.25 + 6.0)),
                                   max(0.0, deadline - time.monotonic()))
                logger.info(
                    "Single goal optional Nav2 spin: delta=%.3f rad timeout=%.1fs",
                    yaw_delta, spin_timeout)
                with self.navigator.operation_budget(deadline, self._recovery_canceled):
                    spin_accepted = self._spin_action(
                        spin_dist=float(yaw_delta),
                        time_allowance=int(math.ceil(spin_timeout)))
                if not spin_accepted:
                    logger.warning("Single goal Nav2 spin rejected")
                else:
                    spin_result = self._wait_current_task_result(
                        "single_goal_spin_finalize",
                        timeout_sec=spin_timeout)
                    if spin_result == self.TaskResult.CANCELED:
                        return self.TaskResult.CANCELED
                    if spin_result != self.TaskResult.SUCCEEDED:
                        logger.warning("Single goal Nav2 spin result: %s", spin_result)
                time.sleep(0.15)
                continue

        x_end, y_end, t_end = self.navigator.getCurrentPose()
        d_end = self._distance_xy(float(x_end), float(y_end), float(target_x), float(target_y))
        y_end_err = abs(self._normalize_angle(float(target_theta) - float(t_end)))
        logger.warning(
            "Single goal finalize timed out after %.1fs: dist=%.3f m yaw=%.3f rad "
            "(tol %.3f m / %.3f rad)",
            float(self.single_final_refine_timeout),
            d_end,
            y_end_err,
            accept_distance,
            self.single_final_yaw_tolerance)
        self._stop_direct_cmd()
        return self.TaskResult.FAILED

    def _wait_precision_navigation(self, context, x, y, theta, tolerance, deadline):
        """精修失败先核对实际位置，仍未到达时在剩余预算内复用导航恢复。"""
        result = self._wait_current_task_result(
            context, timeout_sec=min(self.single_final_nav_wait_timeout,
                                     max(0.0, deadline - time.monotonic())), drift_recovery=True)
        if result == self.TaskResult.CANCELED or self._recovery_canceled():
            return self.TaskResult.CANCELED
        if result == self.TaskResult.SUCCEEDED:
            return result
        if not self._cancel_queue_nav_and_wait(context, timeout_sec=3.0):
            self._set_navigation_failure('NAV2_CANCEL_TIMEOUT', 'Precise navigation action did not stop.')
            return self.TaskResult.FAILED
        self._stop_direct_cmd()
        healthy, reason = self.server._check_navigation_pose_health(require_good=False)
        if not healthy:
            self._set_navigation_failure('FINALIZE_LOCALIZATION_UNAVAILABLE', reason)
            return self.TaskResult.FAILED
        px, py, yaw = self.navigator.getCurrentPose()
        if not all(math.isfinite(v) for v in (px, py, yaw)):
            self._set_navigation_failure('FINALIZE_LOCALIZATION_UNAVAILABLE', 'Nonfinite precise navigation pose.')
            return self.TaskResult.FAILED
        if self._distance_xy(px, py, x, y) <= tolerance:
            # Nav2 失败不等于位置未到达；朝向仍由外层对齐并验证稳定保持。
            return self.TaskResult.SUCCEEDED
        if getattr(self.server, 'layered_recovery_enabled', False) and time.monotonic() < deadline:
            result = self._wait_navigation_with_recovery(
                float(x), float(y), float(theta),
                deadline=deadline,
                behavior_tree=self.precise_behavior_tree)
            if result == self.TaskResult.CANCELED or self._recovery_canceled():
                return self.TaskResult.CANCELED
            if result == self.TaskResult.SUCCEEDED:
                return result
        if self._navigation_failure is None:
            self._set_navigation_failure('FINALIZE_NAVIGATION_FAILED', 'Precise XY navigation failed.')
        return self.TaskResult.FAILED

    def _wait_current_task_result(self, context, timeout_sec=None, drift_recovery=True):
        start_time = time.monotonic()
        while not self.navigator.isTaskComplete():
            if self._get_state() == self.RobotState.CANCELLING:
                return self.TaskResult.CANCELED
            if drift_recovery and not self._recover_from_pose_drift(context):
                return self.TaskResult.FAILED
            if timeout_sec is not None and time.monotonic() - start_time > timeout_sec:
                logger.warning("%s timed out after %.1fs; cancelling current action.", context, timeout_sec)
                self.navigator.cancelTask()
                return self.TaskResult.FAILED
            time.sleep(0.5)
        return self.navigator.getResult()

    def _publish_direct_cmd(self, linear_x=0.0, angular_z=0.0, velocity_owner='alignment'):
        moving = abs(linear_x) > 1e-9 or abs(angular_z) > 1e-9
        if moving:
            self._velocity_owner = velocity_owner
            self._velocity_owner_time = time.monotonic()
        elif getattr(self, '_velocity_owner', 'idle') in {'alignment', 'escape'}:
            self._velocity_owner = 'idle'
        cmd = Twist()
        cmd.linear.x = float(linear_x)
        cmd.angular.z = float(angular_z)
        if (
            bool(getattr(self.server, "_docking_collision_bypass_active", False)) and
            getattr(self.server, "raw_cmd_vel_pub", None) is not None
        ):
            self.server.raw_cmd_vel_pub.publish(cmd)
            return
        self.cmd_vel_pub.publish(cmd)

    def _stop_direct_cmd(self):
        for _ in range(3):
            self._publish_direct_cmd()
            time.sleep(0.05)

    def _wait_direct_alignment_pose_health(self, label, timeout_sec=None):
        """Wait for stable localization before/while commanding final yaw."""
        timeout = (
            float(timeout_sec) if timeout_sec is not None
            else float(getattr(self.server, 'final_alignment_health_timeout_sec', 4.0))
        )
        required = int(getattr(
            self.server, 'final_alignment_health_stable_samples', 3))
        deadline = time.monotonic() + max(0.0, timeout)
        healthy = 0
        last_reason = 'localization health unavailable'
        while time.monotonic() < deadline:
            if self._get_state() == self.RobotState.CANCELLING:
                return False
            try:
                ok, last_reason = self.server._check_navigation_pose_health(
                    require_good=False)
            except Exception as error:
                ok = False
                last_reason = f'pose health exception: {error}'
            if ok:
                healthy += 1
                if healthy >= max(2, required):
                    return True
            else:
                healthy = 0
                self._stop_direct_cmd()
            time.sleep(0.15)
        logger.warning(
            '%s yaw alignment deferred because localization did not stabilize: %s',
            label, last_reason)
        return False

    def _direct_align_yaw(
        self,
        target_theta,
        yaw_tolerance,
        timeout_sec,
        min_speed,
        max_speed,
        label,
        gain=0.8,
        use_odom=False,
    ):
        deadline = time.monotonic() + max(0.0, float(timeout_sec))
        last_yaw_error = None

        # Close-range steering used to require 3 consecutive samples inside the
        # exact threshold.  Near the threshold, encoder/IMU quantisation plus
        # motor dead-band made the controller dither between e.g. 0.048 and
        # 0.052 rad forever even though the physical heading was already good.
        #
        # Use a Schmitt-trigger style settle window instead:
        #   * enter "aligned" at yaw_tolerance,
        #   * command zero while inside a slightly wider release band,
        #   * accept after a short dwell at rest,
        #   * resume rotation only if the error leaves the release band.
        #
        # This prevents a diagnostic/verification rule from blocking the actual
        # docking motion while still rejecting a genuinely bad heading.
        enter_tolerance = max(0.001, float(yaw_tolerance))
        release_tolerance = enter_tolerance + max(0.02, enter_tolerance * 0.5)
        settle_sec = 0.25
        aligned_since = None

        logger.warning(
            "%s direct yaw alignment started: target=%.3f rad tol=%.3f rad "
            "release=%.3f rad gain=%.2f source=%s",
            label,
            target_theta,
            enter_tolerance,
            release_tolerance,
            float(gain),
            'odom' if use_odom else 'map')

        if not use_odom:
            if not self._wait_direct_alignment_pose_health(
                    label, timeout_sec=min(float(getattr(
                        self.server, 'final_alignment_health_timeout_sec', 4.0)),
                        max(0.0, deadline - time.monotonic()))):
                self._stop_direct_cmd()
                return False
            next_health_check = time.monotonic()
        else:
            next_health_check = None

        while time.monotonic() < deadline:
            if self._get_state() == self.RobotState.CANCELLING:
                self._stop_direct_cmd()
                return False

            if not use_odom and time.monotonic() >= next_health_check:
                try:
                    pose_ok, pose_reason = self.server._check_navigation_pose_health(
                        require_good=False)
                except Exception as error:
                    pose_ok = False
                    pose_reason = f'pose health exception: {error}'
                if not pose_ok:
                    self._stop_direct_cmd()
                    logger.warning(
                        "%s yaw alignment paused for localization health: %s",
                        label, pose_reason)
                    if not self._wait_direct_alignment_pose_health(label):
                        return False
                next_health_check = time.monotonic() + 0.30

            if use_odom:
                pose = self._get_latest_odom_pose(max_age=0.5)
                if pose is None or len(pose) < 3:
                    self._stop_direct_cmd()
                    logger.error("%s yaw alignment lost fresh odometry", label)
                    return False
                current_theta = float(pose[2])
            else:
                _, _, current_theta = self.navigator.getCurrentPose()

            yaw_delta = self._normalize_angle(target_theta - current_theta)
            last_yaw_error = abs(yaw_delta)
            now_mono = time.monotonic()

            if aligned_since is not None:
                if last_yaw_error <= release_tolerance:
                    self._publish_direct_cmd()
                    if now_mono - aligned_since >= settle_sec:
                        self._stop_direct_cmd()
                        logger.info(
                            "%s direct yaw alignment verified at rest: "
                            "error=%.3f rad (tol=%.3f, release=%.3f)",
                            label,
                            last_yaw_error,
                            enter_tolerance,
                            release_tolerance)
                        return True
                    time.sleep(0.1)
                    continue
                aligned_since = None

            if last_yaw_error <= enter_tolerance:
                aligned_since = now_mono
                self._publish_direct_cmd()
                time.sleep(0.1)
                continue

            angular = float(gain) * yaw_delta
            angular = max(
                -float(max_speed),
                min(float(max_speed), angular))
            if abs(angular) < float(min_speed):
                angular = math.copysign(float(min_speed), yaw_delta)
            self._publish_direct_cmd(0.0, angular)
            time.sleep(0.1)

        # A hard timeout should not turn an already acceptable physical pose
        # into a failed go-home task.  Stop first, then accept only when the
        # final measured heading is actually inside the requested tolerance.
        self._stop_direct_cmd()
        if last_yaw_error is not None and last_yaw_error <= enter_tolerance:
            logger.warning(
                "%s direct yaw alignment reached timeout but final heading is "
                "inside tolerance: error=%.3f <= %.3f rad; accepting handoff",
                label,
                last_yaw_error,
                enter_tolerance)
            return True

        logger.error(
            "%s direct yaw alignment timed out: last_error=%.3f rad "
            "(tol=%.3f, release=%.3f)",
            label,
            last_yaw_error if last_yaw_error is not None else float('nan'),
            enter_tolerance,
            release_tolerance)
        return False

    def _direct_align_home_yaw(self, target_theta):
        return self._direct_align_yaw(
            target_theta,
            self.home_dock_yaw_tolerance,
            self.home_dock_direct_align_timeout,
            self.home_dock_direct_align_min_speed,
            self.home_dock_direct_align_max_speed,
            "Go-home docking pose")

    def _direct_align_home_back_in_yaw(self, tag0_theta):
        back_in_theta = self._normalize_angle(float(tag0_theta) + math.pi)
        return self._direct_align_yaw(
            back_in_theta,
            self.home_dock_back_in_yaw_tolerance,
            self.home_dock_back_in_align_timeout,
            self.home_dock_back_in_align_min_speed,
            self.home_dock_back_in_align_max_speed,
            "Go-home back-in docking yaw")

    def _ensure_nav2_idle(self, context, timeout_sec=3.0):
        stopped = self._cancel_queue_nav_and_wait(context, timeout_sec=timeout_sec)
        self._stop_direct_cmd()
        get_motion = getattr(self.server, '_get_motion_snapshot', None)
        if stopped and callable(get_motion):
            deadline = time.monotonic() + max(0.0, timeout_sec)
            while time.monotonic() < deadline:
                if self._recovery_canceled():
                    return False
                motion = get_motion()
                if not motion['motion_action_active'] and not motion['cmd_vel_active']:
                    break
                time.sleep(0.1)
            else:
                stopped = False
        if not stopped:
            self._go_home_failure = ('NAV2_CANCEL_TIMEOUT', 'Previous navigation action did not stop.')
        return stopped

    def _direct_drive_distance(
            self, distance, speed, label, completion_distance=None,
            timeout_enabled=True, use_odom=False, timeout_sec=None):
        distance = max(0.0, float(distance))
        speed = float(speed)
        completion_distance = distance if completion_distance is None else min(
            distance, max(0.0, float(completion_distance)))
        if completion_distance <= 1e-3:
            return True

        def read_pose():
            pose = (
                self._get_latest_odom_pose(max_age=0.5)
                if use_odom and hasattr(self, '_get_latest_odom_pose')
                else self.navigator.getCurrentPose()
            )
            if pose is None or len(pose) < 2:
                raise RuntimeError("pose is unavailable")
            x, y = float(pose[0]), float(pose[1])
            if not math.isfinite(x) or not math.isfinite(y):
                raise RuntimeError("pose is not finite")
            return x, y

        try:
            start_x, start_y = read_pose()
        except Exception as e:
            logger.error("%s direct move cannot read start pose: %s", label, e)
            self._stop_direct_cmd()
            return False

        deadline = None
        blocked_since = None
        started_at = time.monotonic()
        if timeout_enabled:
            timeout = (
                max(1.5, distance / max(0.01, abs(speed)) + 1.0)
                if timeout_sec is None else max(1.5, float(timeout_sec)))
            deadline = time.monotonic() + timeout
        else:
            logger.info(
                "%s direct move has no timeout: complete at %.3f m "
                "(target up to %.3f m)",
                label, completion_distance, distance)

        try:
            while deadline is None or time.monotonic() < deadline:
                if (
                    self._cancel_requested.is_set() or
                    self._get_state() == self.RobotState.CANCELLING
                ):
                    return False
                try:
                    x_now, y_now = read_pose()
                except Exception as e:
                    logger.error("%s direct move lost pose: %s", label, e)
                    return False
                moved = self._distance_xy(start_x, start_y, x_now, y_now)
                if moved >= completion_distance:
                    logger.info(
                        "%s direct move verified: %.3f/%.3f m "
                        "(target up to %.3f m)",
                        label, moved, completion_distance, distance)
                    return True
                if not timeout_enabled and speed > 0.0:
                    # 离桩仍按距离完成，但持续的实时安全停车必须返回失败。
                    now = time.monotonic()
                    with self._scan_lock:
                        safety = dict(getattr(self.server, '_motion_safety_status', {}))
                    received = safety.get('received', 0.0)
                    if (safety.get('blocked') and received >= started_at and
                            0.0 <= now - received <= 0.6 and
                            (safety.get('requested_vx', 0.0) > 0.0 or
                             safety.get('reason') == 'collision_stop')):
                        if blocked_since is None:
                            blocked_since = now
                        elif now - blocked_since >= 2.0:
                            reason = '%s stopped by motion safety: %s' % (
                                label, safety.get('reason', ''))
                            self._navigation_failure = ('LEAVE_CHARGER_FAILED', reason)
                            logger.error('%s', reason)
                            return False
                    else:
                        blocked_since = None
                self._publish_direct_cmd(speed, 0.0)
                time.sleep(0.1)

            logger.error("%s direct move timed out after %.3f m target", label, distance)
            return False
        finally:
            self._stop_direct_cmd()

    def _direct_forward(
            self, distance, speed, label, completion_distance=None,
            timeout_enabled=True, use_odom=False, timeout_sec=None):
        return self._direct_drive_distance(
            distance, abs(float(speed)), label,
            completion_distance=completion_distance,
            timeout_enabled=timeout_enabled,
            use_odom=use_odom,
            timeout_sec=timeout_sec)

    def _direct_backup(
            self, distance, speed, label, timeout_sec=None, use_odom=False):
        return self._direct_drive_distance(
            distance, -abs(float(speed)), label,
            timeout_sec=timeout_sec, use_odom=use_odom)

    def _home_back_in_yaw(self, tag0_theta):
        return self._normalize_angle(float(tag0_theta) + math.pi)

    def _home_back_in_staging_pose(self, pose, standoff=None):
        tag0_x = float(pose['x'])
        tag0_y = float(pose['y'])
        tag0_theta = self._normalize_angle(float(pose.get('theta', 0.0)))
        distance = self.home_dock_back_in_standoff if standoff is None else float(standoff)
        sx = tag0_x - math.cos(tag0_theta) * distance
        sy = tag0_y - math.sin(tag0_theta) * distance
        return sx, sy, self._home_back_in_yaw(tag0_theta)

    def _home_dock_frame_error(self, current_x, current_y, current_theta, pose):
        tag0_x = float(pose['x'])
        tag0_y = float(pose['y'])
        tag0_theta = self._normalize_angle(float(pose.get('theta', 0.0)))
        dx = float(current_x) - tag0_x
        dy = float(current_y) - tag0_y
        ux = math.cos(tag0_theta)
        uy = math.sin(tag0_theta)
        vx = -math.sin(tag0_theta)
        vy = math.cos(tag0_theta)
        longitudinal = dx * ux + dy * uy
        lateral = dx * vx + dy * vy
        yaw_error = abs(self._normalize_angle(self._home_back_in_yaw(tag0_theta) - float(current_theta)))
        return longitudinal, lateral, yaw_error

    def _freeze_home_dock_pose_in_odom(self, pose):
        """Freeze tag0 into odom at direct-control handoff.

        Nav2/AMCL owns the map-frame approach.  Once the robot is close to the
        charger, direct docking must not chase later AMCL map->odom corrections.
        Convert the configured map-frame dock pose into odom once, then use
        that immutable local target for lateral/longitudinal/yaw alignment.
        """
        odom_pose = self._get_latest_odom_pose(max_age=0.5)
        if odom_pose is None or len(odom_pose) < 3:
            logger.error("Go-home dock frame freeze failed: fresh odometry unavailable")
            return None
        try:
            map_x, map_y, map_yaw = self.navigator.getCurrentPose()
        except Exception as error:
            logger.error("Go-home dock frame freeze failed: map pose unavailable: %s", error)
            return None

        map_x = float(map_x)
        map_y = float(map_y)
        map_yaw = float(map_yaw)
        odom_x = float(odom_pose[0])
        odom_y = float(odom_pose[1])
        odom_yaw = float(odom_pose[2])
        target_map_x = float(pose['x'])
        target_map_y = float(pose['y'])
        target_map_yaw = self._normalize_angle(float(pose.get('theta', 0.0)))

        # map delta -> current base-local coordinates
        dx_map = target_map_x - map_x
        dy_map = target_map_y - map_y
        cos_map = math.cos(map_yaw)
        sin_map = math.sin(map_yaw)
        rel_x = cos_map * dx_map + sin_map * dy_map
        rel_y = -sin_map * dx_map + cos_map * dy_map

        # same base-local vector -> odom coordinates
        cos_odom = math.cos(odom_yaw)
        sin_odom = math.sin(odom_yaw)
        target_odom_x = odom_x + cos_odom * rel_x - sin_odom * rel_y
        target_odom_y = odom_y + sin_odom * rel_x + cos_odom * rel_y
        target_odom_yaw = self._normalize_angle(
            odom_yaw + self._normalize_angle(target_map_yaw - map_yaw))

        frozen = {
            'x': target_odom_x,
            'y': target_odom_y,
            'theta': target_odom_yaw,
            '_frame': 'odom',
        }
        logger.info(
            "Go-home dock frame frozen in odom: map_robot=(%.3f,%.3f,%.3f) "
            "odom_robot=(%.3f,%.3f,%.3f) map_tag0=(%.3f,%.3f,%.3f) "
            "odom_tag0=(%.3f,%.3f,%.3f)",
            map_x, map_y, map_yaw,
            odom_x, odom_y, odom_yaw,
            target_map_x, target_map_y, target_map_yaw,
            target_odom_x, target_odom_y, target_odom_yaw)
        return frozen

    def _prepare_laser_dock_tag0(self, pose, label):
        """用实时地图精确回到 tag_0，并保持正面朝向充电桩。"""
        tag_yaw = self._normalize_angle(float(pose.get('theta', 0.0)))
        xy_tolerance = float(self.home_dock_laser_tag_xy_tolerance)
        yaw_tolerance = float(self.home_dock_laser_tag_yaw_tolerance)
        deadline = time.monotonic() + float(self.home_dock_laser_tag_timeout)
        while time.monotonic() < deadline:
            if self._recovery_canceled():
                return False
            current = self.navigator.getCurrentPose()
            if current is None or len(current) < 3:
                logger.error('%s lost map pose during tag_0 convergence', label)
                return False
            longitudinal, lateral, _ = self._home_dock_frame_error(
                current[0], current[1], current[2], pose)
            yaw_error = abs(self._normalize_angle(tag_yaw - float(current[2])))
            logger.info(
                '%s tag_0 convergence: longitudinal=%.3f lateral=%.3f yaw=%.3f',
                label, longitudinal, lateral, yaw_error)
            if (
                abs(longitudinal) <= xy_tolerance and
                abs(lateral) <= xy_tolerance and
                yaw_error <= yaw_tolerance
            ):
                self._stop_direct_cmd()
                return True
            if abs(longitudinal) > float(self.home_dock_direct_control_radius):
                logger.error('%s refused: tag_0 is outside direct-control range', label)
                return False
            if abs(lateral) > xy_tolerance:
                if not self._align_home_dock_lateral(
                        pose, label, use_odom=False,
                        tolerance=xy_tolerance):
                    return False
                continue
            if yaw_error > yaw_tolerance:
                if not self._direct_align_yaw(
                        tag_yaw, yaw_tolerance,
                        min(self.home_dock_back_in_align_timeout,
                            max(1.0, deadline - time.monotonic())),
                        self.home_dock_back_in_align_min_speed,
                        self.home_dock_back_in_align_max_speed,
                        f'{label} front yaw'):
                    return False
                continue

            step = min(
                abs(longitudinal), float(self.home_dock_laser_tag_step))
            completion = max(0.005, step - 0.01)
            speed = 0.04 if longitudinal < 0.0 else -0.04
            if not self._direct_drive_distance(
                    step, speed, f'{label} longitudinal segment',
                    completion_distance=completion,
                    use_odom=False,
                    timeout_sec=step / 0.04 + 2.0):
                return False
        self._stop_direct_cmd()
        logger.error('%s tag_0 convergence timed out', label)
        return False

    def _laser_dock_scan_distance(self):
        with self._scan_lock:
            scan = self._last_scan
            scan_time = float(getattr(self.server, '_last_scan_monotonic', 0.0))
            generation = int(getattr(self.server, '_scan_generation', 0))
        if scan is None or generation <= 0 or time.monotonic() - scan_time > 0.5:
            return None

        max_x = (
            float(self.home_dock_laser_rear_contact_offset) +
            float(self.home_dock_laser_max_reverse_distance))
        points = []
        angle = float(scan.angle_min)
        for raw_range in scan.ranges:
            if math.isfinite(raw_range) and scan.range_min <= raw_range <= scan.range_max:
                lx = float(raw_range) * math.cos(angle)
                ly = float(raw_range) * math.sin(angle)
                if self.queue_stuck_laser_flip_y:
                    ly = -ly
                x = (
                    self.queue_stuck_laser_offset_x +
                    self.queue_stuck_laser_cos_yaw * lx -
                    self.queue_stuck_laser_sin_yaw * ly)
                y = (
                    self.queue_stuck_laser_offset_y +
                    self.queue_stuck_laser_sin_yaw * lx +
                    self.queue_stuck_laser_cos_yaw * ly)
                if 0.10 <= x <= max_x and abs(y) <= 0.14:
                    points.append(x)
            angle += float(scan.angle_increment)
        if len(points) < 3:
            return None
        nearest = min(points)
        cluster = sorted(value for value in points if value <= nearest + 0.08)
        if len(cluster) < 3:
            return None
        middle = len(cluster) // 2
        distance = (
            cluster[middle] if len(cluster) % 2 else
            0.5 * (cluster[middle - 1] + cluster[middle]))
        return distance, generation

    def _measure_laser_dock_reverse_distance(self, label):
        deadline = time.monotonic() + 2.5
        samples = []
        last_generation = -1
        self._stop_direct_cmd()
        while time.monotonic() < deadline and len(samples) < 5:
            measured = self._laser_dock_scan_distance()
            if measured is not None and measured[1] != last_generation:
                samples.append(measured[0])
                last_generation = measured[1]
            time.sleep(0.05)
        if len(samples) < 5:
            logger.error('%s failed: insufficient fresh centered laser samples', label)
            return None
        samples.sort()
        obstacle_distance = samples[len(samples) // 2]
        reverse_distance = (
            obstacle_distance - float(self.home_dock_laser_rear_contact_offset))
        if not 0.05 <= reverse_distance <= float(
                self.home_dock_laser_max_reverse_distance):
            logger.error(
                '%s refused laser distance: obstacle=%.3f reverse=%.3f',
                label, obstacle_distance, reverse_distance)
            return None
        logger.info(
            '%s measured obstacle %.3f m from base_link; reverse target %.3f m',
            label, obstacle_distance, reverse_distance)
        return reverse_distance

    def _laser_dock_amcl_sample(self):
        snapshot = getattr(self.server, '_amcl_snapshot', None)
        if not callable(snapshot):
            return None
        sample = snapshot()
        if not isinstance(sample, dict):
            return None
        try:
            x = float(sample['x'])
            y = float(sample['y'])
            age = float(sample['age_sec'])
        except (KeyError, TypeError, ValueError):
            return None
        if (
            not all(math.isfinite(value) for value in (x, y, age)) or
            age < 0.0 or
            age > float(self.home_dock_laser_amcl_max_age_sec)
        ):
            return None
        return x, y

    def _reverse_laser_dock_until_charge(
            self, label, target_yaw, target_pose, reverse_distance):
        # 仅这条激光回退倒车：测距只作记录。AMCL 新鲜度、里程计年龄、打滑窗口、
        # 硬距离和倒车时限都不中止。中线偏差只参与转向保持。
        reverse_speed = abs(float(self.home_dock_laser_reverse_speed))
        creep_speed = abs(float(self.home_dock_laser_contact_creep_speed))
        reverse_logged = False
        start_xy = None
        try:
            while True:
                if self._recovery_canceled():
                    return None
                if self.server._is_charge_signal_active():
                    self._stop_direct_cmd()
                    logger.info('%s charge contact received; stopping', label)
                    return True

                current = self._get_latest_odom_pose()
                lateral = 0.0
                yaw_error = 0.0
                traveled = None
                if current is not None and len(current) >= 3:
                    if start_xy is None:
                        start_xy = (float(current[0]), float(current[1]))
                    traveled = self._distance_xy(
                        start_xy[0], start_xy[1],
                        float(current[0]), float(current[1]))
                    _, lateral, _ = self._home_dock_frame_error(
                        current[0], current[1], current[2], target_pose)
                    yaw_error = self._normalize_angle(
                        float(target_yaw) - float(current[2]))
                if not reverse_logged:
                    if current is not None and len(current) >= 3:
                        logger.info(
                            '%s reverse started after yaw acceptance; lateral %.3f m',
                            label, lateral)
                    else:
                        logger.info(
                            '%s reverse started after yaw acceptance; '
                            'odometry unavailable',
                            label)
                    if reverse_distance is None:
                        logger.info(
                            '%s measured reverse distance unavailable; '
                            'continuing until charge',
                            label)
                    else:
                        logger.info(
                            '%s measured reverse distance %.3f m is not a stop limit',
                            label, float(reverse_distance))
                    reverse_logged = True
                speed = reverse_speed
                if (
                    reverse_distance is not None and
                    traveled is not None and
                    traveled >= float(reverse_distance)
                ):
                    speed = creep_speed
                angular = (
                    float(self.home_dock_laser_yaw_hold_gain) * yaw_error -
                    float(self.home_dock_laser_lateral_hold_gain) * lateral)
                angular_limit = abs(float(self.home_dock_laser_angular_max))
                angular = max(-angular_limit, min(angular_limit, angular))
                self._publish_direct_cmd(-speed, angular)
                time.sleep(0.05)
        finally:
            self._stop_direct_cmd()

    def _run_laser_dock_fallback(self, map_pose):
        label = 'Laser dock fallback'
        if not self._prepare_laser_dock_tag0(map_pose, label):
            return 'failed'
        reverse_distance = self._measure_laser_dock_reverse_distance(label)
        if reverse_distance is None:
            logger.warning(
                '%s measured reverse distance unavailable; '
                'continuing to yaw turn and reverse until charge',
                label)
        back_yaw = self._home_back_in_yaw(float(map_pose.get('theta', 0.0)))
        if not self._direct_align_yaw(
                back_yaw, self.home_dock_back_in_yaw_tolerance,
                self.home_dock_back_in_align_timeout,
                self.home_dock_back_in_align_min_speed,
                self.home_dock_back_in_align_max_speed,
                f'{label} back-in yaw'):
            return 'failed'
        frozen_pose = self._freeze_home_dock_pose_in_odom(map_pose)
        if frozen_pose is None:
            return 'failed'
        result = self._reverse_laser_dock_until_charge(
            label, self._home_back_in_yaw(float(frozen_pose['theta'])),
            frozen_pose, reverse_distance)
        if result is True:
            return 'charging'
        if result is None:
            return 'canceled'
        return 'failed'

    def _go_home_dist_to_tag(self, pose):
        current_x, current_y, _ = self.navigator.getCurrentPose()
        return self._distance_xy(current_x, current_y, float(pose['x']), float(pose['y']))

    def _verify_home_back_in_ready(self, pose, log=True):
        current_x, current_y, current_theta = self.navigator.getCurrentPose()
        longitudinal, lateral, yaw_error = self._home_dock_frame_error(
            current_x, current_y, current_theta, pose)
        desired_longitudinal = -self.home_dock_back_in_standoff
        lon_error = longitudinal - desired_longitudinal
        ready = (
            abs(lon_error) <= self.home_dock_back_in_standoff_tolerance and
            abs(lateral) <= self.home_dock_back_in_y_tolerance and
            yaw_error <= self.home_dock_back_in_yaw_tolerance
        )
        if log:
            logger.info(
                "Go-home back-in ready=%s: longitudinal=%.3f target=%.3f lateral=%.3f "
                "yaw=%.3f (tol lon %.3f / lateral %.3f / yaw %.3f)",
                ready,
                longitudinal,
                desired_longitudinal,
                lateral,
                yaw_error,
                self.home_dock_back_in_standoff_tolerance,
                self.home_dock_back_in_y_tolerance,
                self.home_dock_back_in_yaw_tolerance)
        return ready

    def _direct_home_dock_align_from_any_pose(self, pose):
        tag0_theta = self._normalize_angle(float(pose.get('theta', 0.0)))
        back_yaw = self._home_back_in_yaw(tag0_theta)
        standoff = self.home_dock_back_in_standoff

        for attempt in range(1, self.home_dock_back_in_line_align_attempts + 1):
            if self._get_state() == self.RobotState.CANCELLING:
                self._stop_direct_cmd()
                return False

            x_now, y_now, yaw_now = self.navigator.getCurrentPose()
            longitudinal, lateral, yaw_error = self._home_dock_frame_error(
                x_now, y_now, yaw_now, pose)
            lon_err = longitudinal + standoff

            if self._verify_home_back_in_ready(pose, log=True):
                return True

            logger.info(
                "Go-home direct dock align %d/%d: longitudinal=%.3f lon_err=%.3f "
                "lateral=%.3f yaw=%.3f",
                attempt,
                self.home_dock_back_in_line_align_attempts,
                longitudinal,
                lon_err,
                lateral,
                yaw_error)

            if longitudinal > -0.25:
                move = min(0.12, max(0.0, longitudinal + standoff))
                facing_tag_yaw = abs(self._normalize_angle(tag0_theta - yaw_now))
                if move > 0.0 and facing_tag_yaw <= 0.35:
                    logger.info(
                        "Go-home dock escape: facing tag0 (yaw_err=%.3f); "
                        "backing away before turn",
                        facing_tag_yaw)
                    if not self._direct_backup(
                            move, 0.06, "Go-home dock escape from wall"):
                        return False
                    continue
                if not self._direct_align_yaw(
                        back_yaw, 0.08, self.home_dock_back_in_align_timeout,
                        self.home_dock_back_in_align_min_speed,
                        self.home_dock_back_in_align_max_speed,
                        "Go-home dock escape yaw"):
                    return False
                if not self._direct_forward(move, 0.06, "Go-home dock escape from wall"):
                    return False
                continue

            if abs(lateral) > self.home_dock_back_in_y_tolerance:
                lateral_heading = (
                    tag0_theta - math.pi / 2.0
                    if lateral > 0.0
                    else tag0_theta + math.pi / 2.0
                )
                if not self._direct_align_yaw(
                        self._normalize_angle(lateral_heading), 0.10,
                        self.home_dock_back_in_align_timeout,
                        self.home_dock_back_in_align_min_speed,
                        self.home_dock_back_in_align_max_speed,
                        "Go-home dock lateral yaw"):
                    return False
                move = min(self.home_dock_back_in_y_direct_step, abs(lateral))
                move = min(move, self.home_dock_back_in_y_direct_max)
                if not self._direct_forward(move, 0.05, "Go-home dock lateral trim"):
                    return False
                continue

            if abs(lon_err) > self.home_dock_back_in_standoff_tolerance:
                if not self._direct_align_yaw(
                        back_yaw, 0.08, self.home_dock_back_in_align_timeout,
                        self.home_dock_back_in_align_min_speed,
                        self.home_dock_back_in_align_max_speed,
                        "Go-home dock longitudinal yaw"):
                    return False
                move = min(0.08, abs(lon_err))
                if lon_err > 0.0:
                    if not self._direct_forward(
                            move, 0.06, "Go-home dock longitudinal away",
                            timeout_sec=getattr(
                                self, 'home_dock_back_in_direct_timeout', 8.0),
                            use_odom=True):
                        return False
                else:
                    if not self._direct_backup(
                            move, 0.05, "Go-home dock longitudinal toward",
                            timeout_sec=getattr(
                                self, 'home_dock_back_in_direct_timeout', 8.0),
                            use_odom=True):
                        return False
                continue

            if yaw_error > self.home_dock_back_in_yaw_tolerance:
                if not self._direct_align_yaw(
                        back_yaw, self.home_dock_back_in_yaw_tolerance,
                        self.home_dock_back_in_align_timeout,
                        self.home_dock_back_in_align_min_speed,
                        self.home_dock_back_in_align_max_speed,
                        "Go-home dock final back-in yaw"):
                    return False
                continue

        logger.error("Direct home dock alignment failed after %d attempts",
                     self.home_dock_back_in_line_align_attempts)
        return False

    def _align_home_dock_lateral(
            self, pose, label, use_odom=False, tolerance=None):
        """Closed-loop lateral alignment in one consistent reference frame.

        The old implementation moved at most one 2.5 cm step and returned
        success without re-measuring the residual error.  That allowed a large
        persistent charger-side offset.  Re-measure after every small motion
        and only return success after the configured tolerance is actually met.
        """
        max_attempts = max(1, int(getattr(
            self, 'home_dock_back_in_line_align_attempts', 25)))
        max_lateral = max(
            self.home_dock_back_in_y_tolerance,
            float(getattr(self, 'home_dock_back_in_y_direct_max', 0.35)))
        target_tolerance = (
            float(self.home_dock_back_in_y_tolerance)
            if tolerance is None else max(0.001, float(tolerance)))
        step = max(0.005, float(getattr(
            self, 'home_dock_back_in_y_direct_step', 0.025)))
        tag0_theta = self._normalize_angle(float(pose.get('theta', 0.0)))

        def read_pose():
            if use_odom:
                current = self._get_latest_odom_pose(max_age=0.5)
                if current is None or len(current) < 3:
                    raise RuntimeError('fresh odometry unavailable')
                return tuple(float(v) for v in current[:3])
            current = self.navigator.getCurrentPose()
            if current is None or len(current) < 3:
                raise RuntimeError('map pose unavailable')
            return tuple(float(v) for v in current[:3])

        initial_lateral = None
        for attempt in range(1, max_attempts + 1):
            if self._get_state() == self.RobotState.CANCELLING:
                self._stop_direct_cmd()
                return False
            try:
                current_x, current_y, current_theta = read_pose()
            except Exception as error:
                logger.error("%s lateral alignment lost pose: %s", label, error)
                return False

            _, lateral, _ = self._home_dock_frame_error(
                current_x, current_y, current_theta, pose)
            if initial_lateral is None:
                initial_lateral = lateral
                if abs(initial_lateral) > max_lateral:
                    logger.error(
                        "%s lateral error %.3f m exceeds direct-control limit %.3f m; "
                        "refusing large blind side-step",
                        label, initial_lateral, max_lateral)
                    return False

            logger.info(
                "%s lateral alignment %d/%d: error=%.3f m tolerance=%.3f m frame=%s",
                label, attempt, max_attempts, lateral,
                target_tolerance,
                'odom' if use_odom else 'map')
            if abs(lateral) <= target_tolerance:
                logger.info(
                    "%s lateral alignment verified: residual=%.3f m",
                    label, lateral)
                return True

            lateral_heading = (
                tag0_theta - math.pi / 2.0
                if lateral > 0.0 else
                tag0_theta + math.pi / 2.0)
            if not self._direct_align_yaw(
                    self._normalize_angle(lateral_heading), 0.10,
                    self.home_dock_back_in_align_timeout,
                    self.home_dock_back_in_align_min_speed,
                    self.home_dock_back_in_align_max_speed,
                    f'{label} lateral yaw',
                    use_odom=use_odom):
                return False

            move = min(step, abs(lateral))
            if not self._direct_forward(
                    move, 0.05, f'{label} lateral trim',
                    timeout_sec=getattr(
                        self, 'home_dock_back_in_direct_timeout', 8.0),
                    use_odom=use_odom):
                return False

        try:
            current_x, current_y, current_theta = read_pose()
            _, lateral, _ = self._home_dock_frame_error(
                current_x, current_y, current_theta, pose)
        except Exception:
            lateral = float('nan')
        logger.error(
            "%s lateral alignment failed after %d attempts: residual=%.3f m",
            label, max_attempts, lateral)
        return False

    def _home_dock_pose_error(self, current_x, current_y, current_theta, target_x, target_y, target_theta):
        dx = float(current_x) - float(target_x)
        dy = float(current_y) - float(target_y)
        cos_t = math.cos(float(target_theta))
        sin_t = math.sin(float(target_theta))
        longitudinal_error = dx * cos_t + dy * sin_t
        lateral_error = -dx * sin_t + dy * cos_t
        yaw_error = abs(self._normalize_angle(float(target_theta) - float(current_theta)))
        dist_error = math.hypot(dx, dy)
        return dist_error, longitudinal_error, lateral_error, yaw_error

    def _home_dock_approach_pose(self, pose):
        target_x = float(pose['x'])
        target_y = float(pose['y'])
        target_theta = self._normalize_angle(float(pose.get('theta', 0.0)))
        distance = max(0.05, float(self.home_dock_approach_distance))
        approach_x = target_x - math.cos(target_theta) * distance
        approach_y = target_y - math.sin(target_theta) * distance

        if not self._map_bounds_contains(approach_x, approach_y):
            logger.warning(
                "Home docking virtual approach pose is outside map bounds: "
                "approach=(%.2f, %.2f, %.2f), distance=%.2f",
                approach_x, approach_y, target_theta, distance)
        return approach_x, approach_y, target_theta

    def _home_dock_approach_nav_yaw(self, approach_x, approach_y, fallback_theta):
        try:
            current_x, current_y, _ = self.navigator.getCurrentPose()
        except Exception:
            return self._normalize_angle(float(fallback_theta))

        dx = float(approach_x) - float(current_x)
        dy = float(approach_y) - float(current_y)
        if dx * dx + dy * dy < 1e-10:
            return self._normalize_angle(float(fallback_theta))
        return math.atan2(dy, dx)

    def _go_home_approach_heading_timeout(self, approach_nav_yaw):
        base_timeout = float(self.home_dock_direct_align_timeout)
        try:
            _, _, current_theta = self.navigator.getCurrentPose()
        except Exception:
            return base_timeout

        yaw_error = abs(self._normalize_angle(float(approach_nav_yaw) - float(current_theta)))
        expected_speed = max(0.08, float(self.home_dock_direct_align_max_speed))
        dynamic_timeout = yaw_error / expected_speed + 8.0
        return max(base_timeout, min(40.0, dynamic_timeout))

    def _go_home_camera_yaw_timeout(self, target_theta):
        return self._go_home_approach_heading_timeout(target_theta)

    def _go_home_approach_nav_timeout(self, approach_x, approach_y):
        floor_timeout = float(self.home_dock_approach_timeout)
        try:
            current_x, current_y, _ = self.navigator.getCurrentPose()
            dist = self._distance_xy(current_x, current_y, approach_x, approach_y)
        except Exception:
            return max(floor_timeout, 90.0)
        scaled = dist / 0.22 + 30.0
        return max(floor_timeout, min(180.0, scaled))

    def _is_at_home_staging(self, approach_x, approach_y):
        try:
            current_x, current_y, _ = self.navigator.getCurrentPose()
        except Exception:
            return False
        accept = float(getattr(self, 'home_dock_staging_accept_distance', 0.45))
        return self._distance_xy(current_x, current_y, approach_x, approach_y) <= accept

    def _align_front_camera_yaw(self, target_theta):
        timeout_sec = self._go_home_camera_yaw_timeout(target_theta)
        timeout_sec = min(timeout_sec, max(0.0, getattr(
            self, '_home_task_deadline', float('inf')) - time.monotonic()))
        if timeout_sec <= 0:
            return False
        max_speed = max(0.24, float(self.home_dock_direct_align_max_speed))
        self.server._set_docking_collision_bypass(True, "go_home_camera_yaw")
        try:
            return self._direct_align_yaw(
                target_theta,
                self.home_dock_yaw_tolerance,
                timeout_sec,
                self.home_dock_direct_align_min_speed,
                max_speed,
                "Go-home front camera yaw")
        finally:
            self.server._set_docking_collision_bypass(False, "go_home_camera_yaw_done")

    def _prepare_home_docking_pose(self, pose):
        target_theta = self._normalize_angle(float(pose.get('theta', 0.0)))
        approach_x, approach_y, approach_theta = self._home_dock_approach_pose(pose)
        navigation_deadline = min(
            time.monotonic() + self._go_home_approach_nav_timeout(approach_x, approach_y) + 180.0,
            getattr(self, '_home_task_deadline', float('inf')) - 5.0)
        if self._recovery_canceled():
            return self.TaskResult.CANCELED
        dist_to_tag = self._go_home_dist_to_tag(pose)
        if (not self.home_dock_approach_enabled and
                dist_to_tag <= self.home_dock_direct_control_radius):
            if not self._ensure_nav2_idle('go_home_direct_zone', timeout_sec=3.0):
                return self.TaskResult.CANCELED if self._recovery_canceled() else self.TaskResult.FAILED
            if not self._align_front_camera_yaw(target_theta):
                logger.warning('桩前相机朝向未收敛，交由视觉搜索确认目标')
            return self.TaskResult.SUCCEEDED
        if time.monotonic() >= navigation_deadline:
            self._go_home_failure = ('RETURN_HOME_TIMEOUT', 'Return-home navigation budget expired.')
            return self.TaskResult.FAILED
        if self.home_dock_approach_enabled:
            approach_nav_yaw = self._home_dock_approach_nav_yaw(
                approach_x, approach_y, approach_theta)
            # 起步航向由 RPP 按实际路径决定，避免先朝目标直线方向做无效旋转。
            with self.navigator.operation_budget(navigation_deadline, self._recovery_canceled):
                accepted = self._dispatch_nav2_action(
                    lambda: self.navigator.goToPoseByPoint(
                        approach_x, approach_y, approach_nav_yaw,
                        behavior_tree=self.go_home_behavior_tree))
            if accepted is None:
                return self.TaskResult.CANCELED
            if not accepted:
                return self.TaskResult.FAILED
            approach_result = self._wait_navigation_with_recovery(
                approach_x, approach_y, approach_nav_yaw,
                deadline=navigation_deadline, behavior_tree=self.go_home_behavior_tree)
            if approach_result == self.TaskResult.CANCELED:
                return approach_result
            if approach_result != self.TaskResult.SUCCEEDED and not self._is_at_home_staging(approach_x, approach_y):
                return self.TaskResult.FAILED
        if not self._ensure_nav2_idle('go_home_virtual_approach_handoff', timeout_sec=3.0):
            return self.TaskResult.CANCELED if self._recovery_canceled() else self.TaskResult.FAILED
        if not self._align_front_camera_yaw(target_theta):
            logger.warning('到达桩前但相机朝向未收敛，交由视觉搜索确认目标')
        return self.TaskResult.SUCCEEDED

    def _ensure_home_docking_pose(self, pose):
        target_x = float(pose['x'])
        target_y = float(pose['y'])
        target_theta = self._normalize_angle(float(pose.get('theta', 0.0)))

        for attempt in range(self.home_dock_refine_attempts + 1):
            current_x, current_y, current_theta = self.navigator.getCurrentPose()
            dist_error, longitudinal_error, lateral_error, yaw_error = self._home_dock_pose_error(
                current_x, current_y, current_theta,
                target_x, target_y, target_theta)
            position_ok = (
                abs(lateral_error) <= self.home_dock_lateral_tolerance and
                abs(longitudinal_error) <= self.home_dock_longitudinal_tolerance
            )
            yaw_refine_allowed = (
                abs(lateral_error) <= self.home_dock_lateral_tolerance and
                dist_error <= self.home_dock_position_tolerance
            )
            if (
                position_ok and
                yaw_error <= self.home_dock_yaw_tolerance
            ):
                logger.info(
                    "Go-home docking pose verified: dist=%.3f m longitudinal=%.3f m "
                    "lateral=%.3f m yaw=%.3f rad",
                    dist_error, longitudinal_error, lateral_error, yaw_error)
                return True

            if attempt >= self.home_dock_refine_attempts:
                if yaw_refine_allowed:
                    logger.warning(
                        "Go-home docking pose Nav2 heading refinement did not reach tolerance; "
                        "falling back to direct yaw alignment: dist=%.3f m longitudinal=%.3f m "
                        "lateral=%.3f m yaw=%.3f rad",
                        dist_error,
                        longitudinal_error,
                        lateral_error,
                        yaw_error)
                    if self._direct_align_home_yaw(target_theta):
                        current_x, current_y, current_theta = self.navigator.getCurrentPose()
                        dist_error, longitudinal_error, lateral_error, yaw_error = self._home_dock_pose_error(
                            current_x, current_y, current_theta,
                            target_x, target_y, target_theta)
                        position_ok = (
                            abs(lateral_error) <= self.home_dock_lateral_tolerance and
                            abs(longitudinal_error) <= self.home_dock_longitudinal_tolerance
                        )
                        if (
                            position_ok and
                            yaw_error <= self.home_dock_yaw_tolerance
                        ):
                            logger.info(
                                "Go-home docking pose verified after direct yaw alignment: "
                                "dist=%.3f m longitudinal=%.3f m lateral=%.3f m yaw=%.3f rad",
                                dist_error, longitudinal_error, lateral_error,
                                yaw_error)
                            return True
                logger.error(
                    "Go-home docking pose is not aligned after refinement: "
                    "dist=%.3f m longitudinal=%.3f m lateral=%.3f m yaw=%.3f rad "
                    "(tol longitudinal %.3f m / lateral %.3f m / yaw %.3f rad). "
                    "Docking will not start.",
                    dist_error, longitudinal_error, lateral_error, yaw_error,
                    self.home_dock_longitudinal_tolerance,
                    self.home_dock_lateral_tolerance,
                    self.home_dock_yaw_tolerance)
                return False

            logger.warning(
                "Go-home docking pose refinement %d/%d: dist=%.3f m longitudinal=%.3f m "
                "lateral=%.3f m yaw=%.3f rad",
                attempt + 1,
                self.home_dock_refine_attempts,
                dist_error,
                longitudinal_error,
                lateral_error,
                yaw_error)

            if not position_ok:
                accepted = self._dispatch_nav2_action(
                    lambda: self.navigator.goToPoseByPoint(
                        target_x, target_y, target_theta,
                        behavior_tree=self.go_home_behavior_tree))
                if accepted is None:
                    return False
                if not accepted:
                    logger.error("Go-home refinement goal was rejected by Nav2.")
                    return False
                refine_result = self._wait_current_task_result(
                    "go_home_pose_refine",
                    timeout_sec=self.home_dock_refine_timeout)
                if refine_result == self.TaskResult.CANCELED:
                    return False
                if refine_result != self.TaskResult.SUCCEEDED:
                    logger.warning("Go-home pose refinement did not succeed: %s", refine_result)
                continue

            yaw_delta = self._normalize_angle(target_theta - current_theta)
            spin_timeout = max(8.0, min(self.home_dock_refine_timeout, abs(yaw_delta) / 0.25 + 6.0))
            if not self._spin_action(
                spin_dist=float(yaw_delta),
                time_allowance=int(math.ceil(spin_timeout))
            ):
                logger.error("Go-home heading refinement spin was rejected by Nav2.")
                return False
            spin_result = self._wait_current_task_result(
                "go_home_heading_refine",
                timeout_sec=spin_timeout)
            if spin_result == self.TaskResult.CANCELED:
                return False
            if spin_result != self.TaskResult.SUCCEEDED:
                logger.warning("Go-home heading refinement did not succeed: %s", spin_result)

        return False

    def _maybe_refine_queue_segment_pose(self, idx, total, target):
        if not self.queue_segment_refine_enabled or idx >= total:
            return self.TaskResult.SUCCEEDED

        target_x, target_y, target_theta = target
        current_x, current_y, current_theta = self.navigator.getCurrentPose()
        dist_error = self._distance_xy(current_x, current_y, target_x, target_y)
        yaw_error = abs(self._normalize_angle(float(target_theta) - float(current_theta)))

        if yaw_error <= self.queue_segment_refine_yaw_error:
            return self.TaskResult.SUCCEEDED

        if dist_error > self.queue_segment_refine_distance:
            logger.warning(
                "Queue segment %d/%d heading refinement skipped because position error is large: "
                "dist=%.3f m yaw=%.3f rad",
                idx, total, dist_error, yaw_error)
            return self.TaskResult.FAILED

        yaw_delta = self._normalize_angle(float(target_theta) - float(current_theta))
        spin_timeout = max(
            8.0,
            min(self.queue_segment_refine_timeout, abs(yaw_delta) / 0.25 + 6.0))
        logger.warning(
            "Queue segment %d/%d heading refinement: dist=%.3f m yaw=%.3f rad "
            "delta=%.3f rad timeout=%.1fs",
            idx, total, dist_error, yaw_error, yaw_delta, spin_timeout)

        if not self._spin_action(
            spin_dist=float(yaw_delta),
            time_allowance=int(math.ceil(spin_timeout))
        ):
            logger.warning("Queue segment %d/%d heading refinement spin was rejected by Nav2", idx, total)
            return self.TaskResult.FAILED

        spin_result = self._wait_current_task_result(
            f"queue_segment_{idx}_heading_refine",
            timeout_sec=spin_timeout)
        if spin_result != self.TaskResult.SUCCEEDED:
            logger.warning(
                "Queue segment %d/%d heading refinement did not succeed: %s",
                idx, total, spin_result)
            return spin_result

        _, _, refined_theta = self.navigator.getCurrentPose()
        refined_yaw_error = abs(self._normalize_angle(float(target_theta) - float(refined_theta)))
        if refined_yaw_error > self.queue_segment_refine_yaw_error:
            logger.warning(
                "Queue segment %d/%d heading refinement finished but yaw is still large: %.3f rad",
                idx, total, refined_yaw_error)
            return self.TaskResult.FAILED

        logger.info(
            "Queue segment %d/%d heading refined: yaw=%.3f rad",
            idx, total, refined_yaw_error)
        return self.TaskResult.SUCCEEDED

    def _wait_queue_segment_idle(self, idx, total):
        """Let Nav2 action status settle before sending the next queue goal."""
        if self.queue_segment_settle_sec > 0.0:
            end_time = time.time() + self.queue_segment_settle_sec
            while time.time() < end_time:
                if self._get_state() == self.RobotState.CANCELLING:
                    self.navigator.cancelTask()
                    return False
                time.sleep(0.1)

        deadline = time.time() + max(0.0, self.queue_segment_action_idle_timeout)
        while time.time() < deadline:
            if self._get_state() == self.RobotState.CANCELLING:
                self.navigator.cancelTask()
                return False
            motion = self._get_motion_snapshot()
            if not motion["nav_action_active"] and not motion["cmd_vel_active"]:
                return True
            time.sleep(0.1)

        motion = self._get_motion_snapshot()
        logger.warning(
            "Queue segment %d/%d starts while Nav2 is still settling: active=%s cmd_vel=%s",
            idx, total, motion["active_actions"], motion["cmd_vel"])
        return True

    def _queue_target_has_path(self, x, y, theta):
        goal = PoseStamped()
        goal.header.frame_id = 'map'
        goal.header.stamp = self.navigator.get_clock().now().to_msg()
        goal.pose.position.x = float(x)
        goal.pose.position.y = float(y)
        goal.pose.orientation.z = math.sin(float(theta) / 2.0)
        goal.pose.orientation.w = math.cos(float(theta) / 2.0)

        try:
            path = self.navigator.getPath(PoseStamped(), goal, planner_id='GridBased', use_start=False)
            return bool(path and path.poses)
        except TimeoutError:
            if getattr(self.server, 'layered_recovery_enabled', False):
                raise
            return False
        except Exception as e:
            if getattr(self.server, 'layered_recovery_enabled', False):
                raise TimeoutError(f'Planner request failed: {e}') from e
            logger.warning(
                "Queue segment path precheck failed for target (%.2f, %.2f): %s",
                float(x), float(y), e)
            return False

    def _is_queue_segment_stuck(self, baseline_pose, baseline_time, x, y, theta, target_x, target_y):
        if not self.queue_stuck_recovery_enabled:
            return False
        if self._distance_xy(float(x), float(y), float(target_x), float(target_y)) <= self.queue_stuck_goal_distance_skip:
            return False

        base_x, base_y, base_theta = baseline_pose
        moved = self._distance_xy(float(x), float(y), float(base_x), float(base_y))
        yaw_delta = abs(self._normalize_angle(float(theta) - float(base_theta)))
        if moved >= self.queue_stuck_min_move or yaw_delta >= self.queue_stuck_min_yaw:
            return False

        return time.time() - baseline_time >= self.queue_stuck_timeout

    def _queue_clearance_snapshot(self):
        with self._scan_lock:
            scan = self._last_scan
            received_at = getattr(self.server, '_last_scan_time', 0.0)
            if received_at > 0.0:
                scan_age = time.time() - received_at
            else:
                received_mono = getattr(self.server, '_last_scan_monotonic', 0.0)
                scan_age = (
                    time.monotonic() - received_mono
                    if received_mono > 0.0 else float('inf'))

        if scan is None or scan_age > self.queue_stuck_scan_max_age:
            return None

        left_min = None
        right_min = None
        front_min = None
        valid_points = 0
        doorway_points = 0
        angle = float(scan.angle_min)
        for r in scan.ranges:
            if math.isfinite(r) and scan.range_min <= r <= scan.range_max:
                valid_points += 1
                lx = float(r) * math.cos(angle)
                ly = float(r) * math.sin(angle)
                if self.queue_stuck_laser_flip_y:
                    ly = -ly
                x = (
                    self.queue_stuck_laser_offset_x
                    + self.queue_stuck_laser_cos_yaw * lx
                    - self.queue_stuck_laser_sin_yaw * ly
                )
                y = (
                    self.queue_stuck_laser_offset_y
                    + self.queue_stuck_laser_sin_yaw * lx
                    + self.queue_stuck_laser_cos_yaw * ly
                )
                if 0.10 <= x <= 1.10:
                    if 0.05 <= y <= 0.55:
                        doorway_points += 1
                        left_min = y if left_min is None else min(left_min, y)
                    elif -0.55 <= y <= -0.05:
                        doorway_points += 1
                        right_clearance = abs(y)
                        right_min = right_clearance if right_min is None else min(right_min, right_clearance)
                    elif abs(y) <= 0.18:
                        doorway_points += 1
                        front_min = x if front_min is None else min(front_min, x)
            angle += float(scan.angle_increment)

        left_for_decision = left_min
        right_for_decision = right_min
        if left_for_decision is None and right_for_decision is None:
            if front_min is not None:
                left_for_decision = front_min
                right_for_decision = front_min
        elif left_for_decision is None:
            left_for_decision = right_for_decision
        elif right_for_decision is None:
            right_for_decision = left_for_decision

        return {
            'left': left_min,
            'right': right_min,
            'front': front_min,
            'left_for_decision': left_for_decision,
            'right_for_decision': right_for_decision,
            'scan_age': scan_age,
            'valid_points': valid_points,
            'doorway_points': doorway_points,
        }

    def _queue_escape_backup_safety(self, remaining_distance, require_rear_coverage=False):
        """Fail closed unless the complete new rear sweep is sensor-clear."""
        now = time.monotonic()
        with self._scan_lock:
            scan = self._last_scan
            scan_time = getattr(self, '_last_scan_monotonic', 0.0)
            scan_generation = getattr(self, '_scan_generation', 0)

        max_age = self.queue_stuck_backup_sensor_max_age
        if scan is None or scan_generation <= 0 or now - scan_time > max_age:
            return False, 'scan_stale', scan_generation

        ranges = tuple(scan.ranges)
        angle_increment = float(scan.angle_increment)
        coverage = abs(angle_increment) * max(0, len(ranges) - 1)
        if len(ranges) < 100 or coverage < 6.0:
            return False, 'scan_incomplete', scan_generation

        padding = self.queue_stuck_backup_footprint_padding
        margin = self.queue_stuck_backup_safety_margin
        rear_edge = self.queue_stuck_backup_rear_x - padding
        sweep_min_x = rear_edge - max(0.0, float(remaining_distance)) - margin
        sweep_max_x = rear_edge + margin
        sweep_half_width = self.queue_diag_half_width + padding + margin
        valid_points = 0
        angle = float(scan.angle_min)
        for raw_range in ranges:
            # 沿轨迹后退不能把后方无效回波当作空闲区域。
            if (require_rear_coverage and
                    (math.cos(angle) * self.queue_stuck_laser_cos_yaw -
                     math.sin(angle) * self.queue_stuck_laser_sin_yaw) < -0.25 and
                    not (math.isfinite(raw_range) and scan.range_min <= raw_range <= scan.range_max)):
                return False, 'rear_scan_unknown', scan_generation
            if math.isfinite(raw_range) and scan.range_min <= raw_range <= scan.range_max:
                valid_points += 1
                lx = float(raw_range) * math.cos(angle)
                ly = float(raw_range) * math.sin(angle)
                if self.queue_stuck_laser_flip_y:
                    ly = -ly
                x = (
                    self.queue_stuck_laser_offset_x
                    + self.queue_stuck_laser_cos_yaw * lx
                    - self.queue_stuck_laser_sin_yaw * ly
                )
                y = (
                    self.queue_stuck_laser_offset_y
                    + self.queue_stuck_laser_sin_yaw * lx
                    + self.queue_stuck_laser_cos_yaw * ly
                )
                if sweep_min_x <= x <= sweep_max_x and abs(y) <= sweep_half_width:
                    return (
                        False,
                        f'rear_scan_blocked_x{x:.3f}_y{y:.3f}',
                        scan_generation,
                    )
            angle += angle_increment

        if valid_points < 100:
            return False, 'scan_too_sparse', scan_generation
        return True, 'clear', scan_generation

    def _wait_queue_escape_backup_precheck(self, distance):
        required = self.queue_stuck_backup_precheck_samples
        deadline = time.monotonic() + max(
            1.5, required * self.queue_stuck_backup_sensor_max_age * 2.0)
        safe_samples = 0
        last_scan_generation = -1
        last_reason = 'sensor_not_ready'

        while time.monotonic() < deadline:
            ok, reason, scan_generation = (
                self._queue_escape_backup_safety(distance))
            if scan_generation != last_scan_generation:
                last_scan_generation = scan_generation
                safe_samples = safe_samples + 1 if ok else 0
                last_reason = reason
                if safe_samples >= required:
                    return True
            time.sleep(0.05)

        logger.warning(
            "Queue direct backup precheck rejected after %d/%d safe samples: %s",
            safe_samples, required, last_reason)
        return False

    def _run_queue_direct_backup(self, distance, speed, label, trajectory_guard=None):
        """Low-speed escape used only when Nav2 BackUp cannot leave its start cell."""
        if bool(getattr(self.server, '_docking_collision_bypass_active', False)):
            logger.error("%s refused while docking collision bypass is active", label)
            return False

        self._stop_queue_escape_cmd()
        if not self._wait_queue_escape_backup_precheck(distance):
            return False

        start_pose = self._get_latest_odom_pose(max_age=0.5)
        if start_pose is None:
            logger.error("%s cannot read fresh starting odometry", label)
            return False
        start_x, start_y, start_yaw = map(float, start_pose)
        deadline = time.monotonic() + self.queue_stuck_backup_timeout
        speed = abs(float(speed))
        distance = max(0.0, float(distance))

        logger.warning(
            "%s starting sensor-guarded direct backup %.2f m at %.3f m/s",
            label, distance, speed)
        try:
            while time.monotonic() < deadline:
                if trajectory_guard is not None and not trajectory_guard():
                    logger.warning('%s stopped: trajectory health guard failed', label)
                    return False
                if (
                    self._cancel_requested.is_set() or
                    self._get_state() == self.RobotState.CANCELLING
                ):
                    return False
                pose = self._get_latest_odom_pose(max_age=0.5)
                if pose is None:
                    logger.error("%s lost fresh odometry", label)
                    return False
                x_now, y_now, yaw_now = map(float, pose)
                dx = x_now - start_x
                dy = y_now - start_y
                backward = -(dx * math.cos(start_yaw) + dy * math.sin(start_yaw))
                lateral = abs(-dx * math.sin(start_yaw) + dy * math.cos(start_yaw))
                yaw_error = abs(self._normalize_angle(yaw_now - start_yaw))
                if backward >= distance:
                    logger.info(
                        "%s completed: backward=%.3f m lateral=%.3f m yaw=%.3f rad",
                        label, backward, lateral, yaw_error)
                    return True
                if backward < -0.02 or lateral > 0.04 or yaw_error > 0.08:
                    logger.error(
                        "%s odometry departed escape corridor: backward=%.3f lateral=%.3f yaw=%.3f",
                        label, backward, lateral, yaw_error)
                    return False

                remaining = distance - max(0.0, backward)
                safe, reason, _ = self._queue_escape_backup_safety(remaining)
                if not safe:
                    logger.warning("%s stopped by sensor guard: %s", label, reason)
                    return False

                cmd = Twist()
                cmd.linear.x = -speed
                self._publish_direct_cmd(cmd.linear.x, cmd.angular.z)
                time.sleep(0.1)

            logger.error("%s timed out before moving %.2f m", label, distance)
            return False
        finally:
            self._stop_queue_escape_cmd()

    def _stop_queue_escape_cmd(self):
        for _ in range(3):
            cmd = Twist()
            self.cmd_vel_pub.publish(cmd)
            time.sleep(0.05)

    def _wait_for_new_queue_scan(self, previous_generation, timeout=1.0):
        deadline = time.monotonic() + max(0.1, float(timeout))
        while time.monotonic() < deadline:
            with self._scan_lock:
                generation = getattr(self, '_scan_generation', 0)
                scan_time = getattr(self, '_last_scan_monotonic', 0.0)
            if (
                generation > previous_generation and
                time.monotonic() - scan_time <= self.queue_stuck_backup_sensor_max_age
            ):
                return True
            time.sleep(0.05)
        return False

    def _queue_side_clearances(self):
        snapshot = self._queue_clearance_snapshot()
        if snapshot is None:
            return None
        left_min = snapshot['left_for_decision']
        right_min = snapshot['right_for_decision']
        if left_min is None or right_min is None:
            return None
        return left_min, right_min

    def _log_queue_doorway_diagnostic(
            self, idx, total, attempt, recovery_count, x, y, theta, target_x, target_y, target_theta,
            moved, yaw_moved, baseline_age, tag=None):
        if not self.queue_doorway_diag_enabled:
            return

        snapshot = self._queue_clearance_snapshot()
        dist_to_goal = self._distance_xy(float(x), float(y), float(target_x), float(target_y))
        target_yaw_error = abs(self._normalize_angle(float(target_theta) - float(theta)))
        left = right = front = scan_age = None
        valid_points = doorway_points = 0
        left_margin = right_margin = None
        if snapshot is not None:
            left = snapshot['left']
            right = snapshot['right']
            front = snapshot['front']
            scan_age = snapshot['scan_age']
            valid_points = snapshot['valid_points']
            doorway_points = snapshot['doorway_points']
            if left is not None:
                left_margin = left - self.queue_diag_half_width
            if right is not None:
                right_margin = right - self.queue_diag_half_width

        logger.warning(
            "QUEUE_DOORWAY_DIAG segment=%d/%d tag=%s attempt=%d recovery_next=%d/%d "
            "pose=(%.2f,%.2f,%.2f) target=(%.2f,%.2f,%.2f) dist=%.3f yaw_err=%.3f "
            "stuck_window=%.1fs moved=%.3f yaw_moved=%.3f "
            "scan_age=%s valid_pts=%d doorway_pts=%d left=%s right=%s front=%s "
            "left_margin=%s right_margin=%s half_width=%.3f",
            idx, total, tag or f"waypoint_{idx}", attempt, recovery_count,
            self.queue_stuck_max_recoveries,
            float(x), float(y), float(theta), float(target_x), float(target_y), float(target_theta),
            dist_to_goal, target_yaw_error, baseline_age, moved, yaw_moved,
            "none" if scan_age is None else f"{scan_age:.3f}",
            valid_points, doorway_points,
            "none" if left is None else f"{left:.3f}",
            "none" if right is None else f"{right:.3f}",
            "none" if front is None else f"{front:.3f}",
            "none" if left_margin is None else f"{left_margin:.3f}",
            "none" if right_margin is None else f"{right_margin:.3f}",
            self.queue_diag_half_width)

    def _log_queue_nav2_failure_diagnostic(
            self, idx, total, attempt, recovery_count, x, y, theta, target_x, target_y, target_theta,
            elapsed, result, tag=None):
        self._log_queue_doorway_diagnostic(
            idx, total, attempt, recovery_count,
            x, y, theta, target_x, target_y, target_theta,
            moved=0.0,
            yaw_moved=0.0,
            baseline_age=elapsed,
            tag=tag)
        logger.warning(
            "QUEUE_NAV2_FAILURE_RECOVERY segment=%d/%d tag=%s attempt=%d "
            "result=%s elapsed=%.1fs recovery_next=%d/%d",
            idx, total, tag or f"waypoint_{idx}", attempt, result, elapsed,
            recovery_count, self.queue_nav2_failure_max_recoveries)

    def _finalize_queue_segment_pose(
            self, idx, total, target_x, target_y, target_theta, tag=None, waypoint=None):
        """
        Nav2 may report success after XY-only convergence. Hold each queue segment
        until commanded XY and yaw are both within tolerance before advancing.
        """
        if (
            self._is_home_landing_waypoint(idx, total, waypoint=waypoint, tag=tag)
            and ((waypoint or {}).get('skip_yaw_finalize')
                 or self.queue_home_landing_skip_yaw)
        ):
            logger.warning(
                "Ignoring skip_yaw_finalize for %s: every production navigation "
                "point must converge x, y and yaw before its task can run.",
                tag or f"segment_{idx}")

        if not self.queue_segment_finalize_enabled:
            return self._verify_queue_segment_arrival(
                idx, total, target_x, target_y, target_theta, tag=tag)

        self._set_navigation_phase("finalize")
        try:
            return self._finalize_queue_segment_pose_impl(
                idx, total, target_x, target_y, target_theta, tag=tag)
        finally:
            if self._nav_task_active.is_set():
                self._set_navigation_phase("nav2")

    def _queue_yaw_align_timeout(self, yaw_error):
        expected_speed = max(0.01, float(self.queue_final_align_expected_speed))
        margin = max(0.0, float(self.queue_final_align_timeout_margin))
        max_timeout = max(4.0, float(self.queue_final_align_max_timeout))
        return min(max_timeout, max(4.0, abs(float(yaw_error)) / expected_speed + margin))

    def _align_queue_segment_yaw(self, idx, total, tag_label, target_theta, yaw_error, deadline=None):
        timeout_sec = self._queue_yaw_align_timeout(yaw_error)
        if deadline is not None:
            timeout_sec = min(timeout_sec, max(0.0, deadline - time.monotonic()))
        logger.info(
            "Queue segment %d/%d %s yaw dynamic alignment: "
            "yaw=%.3f rad timeout=%.1fs min=%.3f max=%.3f gain=%.2f",
            idx, total, tag_label, abs(float(yaw_error)), timeout_sec,
            self.queue_final_align_min_speed,
            self.queue_final_align_max_speed,
            self.queue_final_direct_yaw_gain)
        return self._direct_align_yaw(
            float(target_theta),
            self.queue_segment_final_yaw_tolerance,
            timeout_sec,
            self.queue_final_align_min_speed,
            self.queue_final_align_max_speed,
            f"Queue segment {idx}/{total} {tag_label} yaw",
            gain=self.queue_final_direct_yaw_gain)

    def _finalize_queue_segment_pose_impl(self, idx, total, target_x, target_y, target_theta, tag=None):
        tag_label = tag or f"segment_{idx}"
        deadline = time.monotonic() + self.queue_segment_final_timeout
        stable_since = None
        xy_no_progress = 0

        while time.monotonic() < deadline:
            if self._get_state() == self.RobotState.CANCELLING:
                self._stop_direct_cmd()
                return self.TaskResult.CANCELED

            healthy, reason = self.server._check_navigation_pose_health(require_good=False)
            if not healthy:
                self._stop_direct_cmd()
                if not self._wait_direct_alignment_pose_health(
                        'finalize', timeout_sec=min(4.0, max(0.0, deadline - time.monotonic()))):
                    self._set_navigation_failure('FINALIZE_LOCALIZATION_UNAVAILABLE', reason)
                    return self.TaskResult.FAILED

            x_now, y_now, theta_now = self.navigator.getCurrentPose()
            dist_now = self._distance_xy(
                float(x_now), float(y_now), float(target_x), float(target_y))
            yaw_now = abs(self._normalize_angle(float(target_theta) - float(theta_now)))

            if dist_now > self.queue_segment_xy_fail_tolerance:
                logger.error(
                    "Queue segment %d/%d finalize aborted: robot %.2fm from %s "
                    "(tol %.2fm); localization may have drifted",
                    idx, total, dist_now, tag_label, self.queue_segment_xy_fail_tolerance)
                self._mark_pose_untrusted(
                    f"queue_segment_{idx}_finalize_xy: {dist_now:.2f}m from {tag_label}")
                return self.TaskResult.FAILED

            in_xy = dist_now <= self.queue_segment_arrival_tolerance
            in_yaw = yaw_now <= self.queue_segment_final_yaw_tolerance

            if in_xy and in_yaw:
                if stable_since is None:
                    stable_since = time.monotonic()
                elif time.monotonic() - stable_since >= self.queue_segment_final_stable_hold:
                    logger.info(
                        "Queue segment %d/%d %s finalized: dist=%.3f m yaw=%.3f rad hold=%.1fs",
                        idx, total, tag_label, dist_now, yaw_now,
                        self.queue_segment_final_stable_hold)
                    self._stop_direct_cmd()
                    return self.TaskResult.SUCCEEDED
                time.sleep(0.12)
                continue

            if in_xy and yaw_now > self.queue_segment_final_yaw_tolerance:
                aligned = self._align_queue_segment_yaw(
                    idx, total, tag_label, target_theta, yaw_now, deadline=deadline)
                x_check, y_check, theta_check = self.navigator.getCurrentPose()
                dist_check = self._distance_xy(
                    float(x_check), float(y_check), float(target_x), float(target_y))
                yaw_check = abs(self._normalize_angle(float(target_theta) - float(theta_check)))
                if (
                    dist_check <= self.queue_segment_arrival_tolerance and
                    yaw_check <= self.queue_segment_final_yaw_tolerance and
                    aligned
                ):
                    logger.info(
                        "Queue segment %d/%d %s yaw aligned; verifying stable "
                        "(x,y,yaw) hold: dist=%.3f m yaw=%.3f rad",
                        idx, total, tag_label, dist_check, yaw_check)
                    self._stop_direct_cmd()
                    stable_since = time.monotonic()
                    time.sleep(0.12)
                    continue
                logger.warning(
                    "Queue segment %d/%d %s yaw alignment still outside tolerance: "
                    "dist=%.3f m yaw=%.3f rad aligned=%s (tol %.3f m / %.3f rad)",
                    idx, total, tag_label, dist_check, yaw_check, aligned,
                    self.queue_segment_arrival_tolerance,
                    self.queue_segment_final_yaw_tolerance)
                time.sleep(0.12)
                continue

            stable_since = None

            if not in_xy:
                logger.info(
                    "Queue segment %d/%d %s XY tighten: dist=%.3f m -> (%.2f, %.2f) target_yaw=%.3f",
                    idx, total, tag_label, dist_now, float(target_x), float(target_y),
                    float(target_theta))
                with self.navigator.operation_budget(deadline, self._recovery_canceled):
                    accepted = self._dispatch_nav2_action(
                        lambda: self.navigator.goToPoseByPoint(
                            float(target_x), float(target_y), float(target_theta),
                            behavior_tree=self.precise_behavior_tree))
                if accepted is None:
                    return self.TaskResult.CANCELED
                if not accepted:
                    logger.warning(
                        "Queue segment %d/%d %s position-tighten goal rejected by Nav2",
                        idx, total, tag_label)
                    return self.TaskResult.FAILED
                nav_wait = self._wait_precision_navigation(
                    f"queue_segment_{idx}_xy_finalize",
                    target_x, target_y, target_theta,
                    self.queue_segment_arrival_tolerance, deadline)
                if nav_wait == self.TaskResult.CANCELED:
                    return self.TaskResult.CANCELED
                if nav_wait != self.TaskResult.SUCCEEDED:
                    self._stop_direct_cmd()
                    return self.TaskResult.FAILED
                x_check, y_check, _ = self.navigator.getCurrentPose()
                dist_check = self._distance_xy(x_check, y_check, target_x, target_y)
                xy_no_progress = (
                    xy_no_progress + 1
                    if dist_check > self.queue_segment_arrival_tolerance and dist_now - dist_check < 0.01
                    else 0)
                if xy_no_progress >= 2:
                    self._set_navigation_failure(
                        'FINALIZE_NO_PROGRESS', 'Queue precise XY correction made no progress.')
                    self._stop_direct_cmd()
                    return self.TaskResult.FAILED
                if nav_wait != self.TaskResult.SUCCEEDED:
                    logger.warning(
                        "Queue segment %d/%d %s XY tighten finished with %s",
                        idx, total, tag_label, nav_wait)
                time.sleep(0.15)
                continue

            self._align_queue_segment_yaw(
                idx, total, tag_label, target_theta, yaw_now)
            time.sleep(0.12)

        x_end, y_end, t_end = self.navigator.getCurrentPose()
        dist_end = self._distance_xy(
            float(x_end), float(y_end), float(target_x), float(target_y))
        yaw_end = abs(self._normalize_angle(float(target_theta) - float(t_end)))
        self._stop_direct_cmd()
        logger.warning(
            "Queue segment %d/%d %s finalize timed out: dist=%.3f m yaw=%.3f rad "
            "(tol %.3f m / %.3f rad)",
            idx, total, tag_label, dist_end, yaw_end,
            self.queue_segment_arrival_tolerance,
            self.queue_segment_final_yaw_tolerance)
        if (
            dist_end <= self.queue_segment_arrival_tolerance and
            yaw_end <= self.queue_segment_final_yaw_tolerance
        ):
            return self.TaskResult.SUCCEEDED
        if dist_end <= self.queue_segment_arrival_tolerance:
            logger.error(
                "Queue segment %d/%d %s finalize timed out with XY ok but yaw wrong: "
                "dist=%.3fm yaw=%.3frad (tol %.3frad)",
                idx, total, tag_label, dist_end, yaw_end,
                self.queue_segment_final_yaw_tolerance)
        if dist_end > self.queue_segment_xy_fail_tolerance:
            self._mark_pose_untrusted(
                f"queue_segment_{idx}_finalize_timeout: {dist_end:.2f}m from {tag_label}")
        return self.TaskResult.FAILED

    def _maybe_anchor_queue_segment_pose(
            self, idx, total, target_x, target_y, target_theta, tag=None, waypoint=None):
        if (
            self._is_home_landing_waypoint(idx, total, waypoint=waypoint, tag=tag) and
            (waypoint or {}).get('skip_anchor', self.queue_home_landing_skip_anchor)
        ):
            logger.info(
                "Queue final tag_0 is home landing; skip anchor until charging is confirmed.")
            return True
        return self.server._post_goal_self_localize_after_queue_segment(
            idx, total, target_x, target_y, target_theta, tag=tag)

    def _verify_queue_segment_xy_arrival(self, idx, total, target_x, target_y, target_theta, tag=None):
        """After Nav2 success, reject only large XY mismatch; yaw is handled in finalize."""
        try:
            x_now, y_now, theta_now = self.navigator.getCurrentPose()
        except Exception as e:
            logger.error(
                "Queue segment %d/%d XY arrival check failed to read pose: %s",
                idx, total, e)
            return self.TaskResult.FAILED

        dist = self._distance_xy(x_now, y_now, float(target_x), float(target_y))
        tag_label = tag or f"segment_{idx}"
        if dist <= self.queue_segment_arrival_tolerance:
            return self.TaskResult.SUCCEEDED

        logger.error(
            "Queue segment %d/%d Nav2 reported success but robot XY mismatches "
            "tag %s (%.2f, %.2f): actual=(%.2f, %.2f) error=dist=%.2fm tol=%.2fm",
            idx, total, tag_label, float(target_x), float(target_y),
            x_now, y_now, dist, self.queue_segment_arrival_tolerance)
        self._mark_pose_untrusted(
            f"queue_segment_{idx}_xy_arrival_mismatch: {dist:.2f}m from {tag_label}")
        return self.TaskResult.FAILED

    def _verify_queue_segment_arrival(self, idx, total, target_x, target_y, target_theta, tag=None):
        """Nav2 may succeed while map pose is far from the commanded tag pose."""
        try:
            x_now, y_now, theta_now = self.navigator.getCurrentPose()
        except Exception as e:
            logger.error(
                "Queue segment %d/%d arrival check failed to read pose: %s",
                idx, total, e)
            return self.TaskResult.FAILED

        dist = self._distance_xy(x_now, y_now, float(target_x), float(target_y))
        yaw_err = abs(self._normalize_angle(float(target_theta) - float(theta_now)))
        tag_label = tag or f"segment_{idx}"
        if (
            dist <= self.queue_segment_arrival_tolerance and
            yaw_err <= self.queue_segment_final_yaw_tolerance
        ):
            return self.TaskResult.SUCCEEDED

        logger.error(
            "Queue segment %d/%d Nav2 reported success but robot pose mismatches "
            "tag %s (%.2f, %.2f, %.2f): actual=(%.2f, %.2f, %.2f) "
            "error=(dist=%.2fm yaw=%.2frad tol=%.2fm/%.2frad)",
            idx, total, tag_label, float(target_x), float(target_y), float(target_theta),
            x_now, y_now, theta_now, dist, yaw_err,
            self.queue_segment_arrival_tolerance, self.queue_segment_final_yaw_tolerance)
        self._mark_pose_untrusted(
            f"queue_segment_{idx}_arrival_mismatch: {dist:.2f}m yaw={yaw_err:.2f}rad from {tag_label}")
        return self.TaskResult.FAILED

    def _queue_recovery_spin_delta(self, recovery_count):
        spin_dist = self.queue_stuck_spin_dist
        if spin_dist <= 0.0:
            return 0.0, "disabled"

        clearances = self._queue_side_clearances()
        if clearances is None:
            sign = -1.0 if recovery_count % 2 else 1.0
            return sign * spin_dist, "scan unavailable; alternating"

        left_min, right_min = clearances
        if left_min is not None and right_min is not None:
            if left_min + self.queue_stuck_side_clearance_deadband < right_min:
                return -spin_dist, f"left closer ({left_min:.2f}m < {right_min:.2f}m)"
            if right_min + self.queue_stuck_side_clearance_deadband < left_min:
                return spin_dist, f"right closer ({right_min:.2f}m < {left_min:.2f}m)"

        if left_min is not None and right_min is None:
            return -spin_dist, f"left side obstacle only ({left_min:.2f}m)"
        if right_min is not None and left_min is None:
            return spin_dist, f"right side obstacle only ({right_min:.2f}m)"

        sign = -1.0 if recovery_count % 2 else 1.0
        return sign * spin_dist, f"side clearances balanced (left={left_min:.2f}m right={right_min:.2f}m); alternating"

    def _queue_snapshot_is_doorway_open(self, snapshot):
        if snapshot is None:
            return False, "scan unavailable"
        left = snapshot.get('left')
        right = snapshot.get('right')
        front = snapshot.get('front')
        if left is None or right is None:
            return False, "missing two-sided doorway returns"
        if left < self.queue_doorway_centering_min_side:
            return False, f"left side too close ({left:.2f}m)"
        if right < self.queue_doorway_centering_min_side:
            return False, f"right side too close ({right:.2f}m)"
        if front is not None and front < self.queue_doorway_centering_min_front:
            return False, f"front blocked ({front:.2f}m)"
        return True, f"left={left:.2f}m right={right:.2f}m front={'none' if front is None else f'{front:.2f}m'}"

    def _run_queue_doorway_centering_assist(
            self, idx, total, attempt, assist_count, target_x, target_y, target_theta, tag=None):
        if not self.queue_doorway_centering_enabled:
            return False

        snapshot = self._queue_clearance_snapshot()
        open_enough, reason = self._queue_snapshot_is_doorway_open(snapshot)
        if not open_enough:
            logger.info(
                "Queue segment %d/%d doorway centering skipped: %s",
                idx, total, reason)
            return False

        tag_label = tag or f"waypoint_{idx}"
        logger.warning(
            "Queue segment %d/%d %s attempt %d doorway centering assist %d/%d starts: %s",
            idx, total, tag_label, attempt, assist_count,
            self.queue_doorway_centering_max_attempts, reason)

        try:
            self.navigator.cancelTask()
            cancel_deadline = time.time() + 2.0
            while not self.navigator.isTaskComplete() and time.time() < cancel_deadline:
                time.sleep(0.05)
        except Exception as e:
            logger.warning(
                "Queue segment %d/%d doorway centering cancel warning: %s",
                idx, total, e)

        try:
            start_x, start_y, _ = self.navigator.getCurrentPose()
        except Exception:
            start_x, start_y = target_x, target_y

        deadline = time.time() + self.queue_doorway_centering_duration
        published = 0
        while time.time() < deadline:
            if self._get_state() == self.RobotState.CANCELLING:
                self._stop_direct_cmd()
                return False

            snapshot = self._queue_clearance_snapshot()
            open_enough, reason = self._queue_snapshot_is_doorway_open(snapshot)
            if not open_enough:
                logger.info(
                    "Queue segment %d/%d doorway centering stops early: %s",
                    idx, total, reason)
                break

            left = float(snapshot['left'])
            right = float(snapshot['right'])
            try:
                cx, cy, ctheta = self.navigator.getCurrentPose()
            except Exception:
                cx, cy, ctheta = start_x, start_y, target_theta

            approach_yaw = self._approach_bearing(
                float(cx), float(cy), float(target_x), float(target_y), float(target_theta))
            yaw_error = self._normalize_angle(approach_yaw - float(ctheta))
            side_error = left - right
            angular = (
                self.queue_doorway_centering_side_gain * side_error +
                self.queue_doorway_centering_yaw_gain * yaw_error
            )
            angular = max(
                -self.queue_doorway_centering_max_wz,
                min(self.queue_doorway_centering_max_wz, angular))

            self._publish_direct_cmd(
                self.queue_doorway_centering_speed,
                angular)
            published += 1
            time.sleep(0.10)

        self._stop_direct_cmd()
        try:
            end_x, end_y, _ = self.navigator.getCurrentPose()
            moved = self._distance_xy(float(start_x), float(start_y), float(end_x), float(end_y))
        except Exception:
            moved = 0.0

        ok = moved >= self.queue_doorway_centering_min_move or published >= 5
        logger.warning(
            "Queue segment %d/%d %s doorway centering assist finished: ok=%s moved=%.3fm "
            "duration=%.1fs published=%d",
            idx, total, tag_label, ok, moved,
            self.queue_doorway_centering_duration, published)
        return ok

    def _queue_waypoint_label(self, idx, waypoint):
        return waypoint.get('tag') or f"waypoint_{idx}"

    def _is_queue_critical_waypoint(self, idx, total, waypoint):
        tag = str(waypoint.get('tag') or '').lower()
        return tag in {'tag0', 'tag_0', 'home', 'charge', 'charging_station'}

    def _set_last_queue_summary(self, summary):
        with self._last_queue_summary_lock:
            self._last_queue_summary = dict(summary) if summary else None

    def _get_last_queue_summary(self):
        with self._last_queue_summary_lock:
            return dict(self._last_queue_summary) if self._last_queue_summary else None

    @staticmethod
    def _is_queue_tf_health_error(reason):
        reason = str(reason)
        return reason.startswith("TF map->base_link") and (
            "unavailable" in reason or "stale" in reason)

    def _recover_queue_tf_health(self, context, initial_reason):
        """Stop Nav2 and require stable TF before retrying the current segment."""
        self.navigator.cancelTask()
        msg = f"{context}: {initial_reason}"
        if not self._is_queue_tf_health_error(initial_reason):
            self._mark_pose_untrusted(msg)
            logger.warning("Navigation cancelled because localization is unhealthy: %s", msg)
            return self.TaskResult.FAILED

        interval_sec = 0.5
        max_checks = max(
            1, int(math.ceil(self.queue_tf_recovery_timeout_sec / interval_sec)))
        required_healthy = max(1, int(self.queue_tf_recovery_healthy_samples))
        healthy_samples = 0
        last_reason = initial_reason
        logger.warning(
            "%s; robot stopped. Waiting up to %.1fs for %d consecutive healthy TF samples.",
            msg, self.queue_tf_recovery_timeout_sec, required_healthy)

        for _ in range(max_checks):
            if (
                self._cancel_requested.is_set() or
                self._get_state() == self.RobotState.CANCELLING
            ):
                return self.TaskResult.CANCELED
            time.sleep(interval_sec)
            if (
                self._cancel_requested.is_set() or
                self._get_state() == self.RobotState.CANCELLING
            ):
                return self.TaskResult.CANCELED

            ok, reason = self._check_pose_health()
            if ok:
                healthy_samples += 1
                if healthy_samples >= required_healthy:
                    cancel_deadline = time.time() + max(
                        0.0,
                        float(getattr(
                            self.server, 'queue_segment_action_idle_timeout', 3.0)))
                    while (
                        not self.navigator.isTaskComplete() and
                        time.time() < cancel_deadline
                    ):
                        if (
                            self._cancel_requested.is_set() or
                            self._get_state() == self.RobotState.CANCELLING
                        ):
                            return self.TaskResult.CANCELED
                        time.sleep(0.1)
                    if not self.navigator.isTaskComplete():
                        logger.error(
                            "%s: TF recovered but the canceled Nav2 action did not settle; "
                            "refusing to dispatch another goal.", context)
                        return self.TaskResult.FAILED
                    logger.info(
                        "%s: TF recovered for %d consecutive samples; retrying current segment.",
                        context, healthy_samples)
                    return self.TaskResult.SUCCEEDED
                continue

            healthy_samples = 0
            last_reason = reason
            if not self._is_queue_tf_health_error(reason):
                failure = f"{context}: {reason}"
                self._mark_pose_untrusted(failure)
                logger.warning(
                    "Navigation cancelled because localization is unhealthy: %s", failure)
                return self.TaskResult.FAILED

        failure = f"{context}: {last_reason}"
        self._mark_pose_untrusted(failure)
        logger.warning(
            "Navigation cancelled because TF did not recover within %.1fs: %s",
            self.queue_tf_recovery_timeout_sec, failure)
        return self.TaskResult.FAILED

    def _queue_skip_or_fail_segment(
            self, idx, total, waypoint, result, summary, consecutive_failures, reason):
        label = self._queue_waypoint_label(idx, waypoint)
        failure = {
            'index': idx,
            'total': total,
            'tag': waypoint.get('tag'),
            'label': label,
            'result': str(result),
            'reason': reason,
        }
        summary['failed'].append(failure)

        code = (self._navigation_failure or ('', ''))[0]
        if code in {'NAV2_SYSTEM_ERROR', 'NAV2_DATA_UNAVAILABLE', 'RECOVERY_EXHAUSTED',
                    'NAV2_CANCEL_TIMEOUT', 'PLANNER_TIMEOUT', 'COSTMAP_REFRESH_TIMEOUT'}:
            # 动作或数据链失败不是点位不可达证据，不让队列连续跳过正常点位。
            logger.error('Queue stopped at %s because navigation execution failed: %s', label, code)
            return False

        if reason == "blocked_obstacle":
            logger.error(
                "Queue segment %d/%d %s remains blocked after deterministic obstacle recovery; "
                "stopping queue without skipping later waypoints.",
                idx, total, label)
            return False

        if not self.queue_continue_on_segment_failure:
            logger.error(
                "Queue segment %d/%d %s failed and continue-on-failure is disabled: %s",
                idx, total, label, result)
            return False

        if self._is_queue_critical_waypoint(idx, total, waypoint):
            logger.error(
                "Queue segment %d/%d %s failed and is critical; stopping queue: %s",
                idx, total, label, result)
            return False

        if consecutive_failures > self.queue_max_consecutive_failures:
            logger.error(
                "Queue segment %d/%d %s failed; consecutive failure limit reached (%d/%d).",
                idx, total, label, consecutive_failures, self.queue_max_consecutive_failures)
            return False

        summary['skipped'].append(failure)
        logger.error(
            "Queue segment %d/%d %s failed with %s; skipping this patrol waypoint and continuing.",
            idx, total, label, result)
        return True

    def _recovery_obstacle_present(self):
        """放弃前再查当前观测，过期的碰撞日志不能证明行人还在。"""
        motion = self._recovery_blocked_motion or {}
        vx, wz = motion.get('requested_vx', 0.0), motion.get('requested_wz', 0.0)
        if vx > 0.012:
            with self._scan_lock:
                scan = self._last_scan
            if not forward_scan_is_safe(scan, vx, wz):
                return True
            # 前方停车带从车头开始，不把车体内部的回波当作前方障碍。
            if self._queue_front_obstacle_distance(max_x=0.75, min_x=0.38,
                    half_width=0.353, min_points=4) is not None:
                return True
            with self._depth_status_lock:
                status = self._depth_status
                age = time.monotonic() - self._depth_status_time
            return bool(status and 0.0 <= age <= 1.5 and status.get('front_obstacle_detected') is True)
        if abs(vx) <= 0.012 and abs(wz) >= 0.03:
            with self._scan_lock:
                scan = self._last_scan
            angle = math.copysign(max(0.18, abs(wz) * 0.8), wz)
            if not rotation_scan_is_safe(scan, angle, require_observation=False):
                return True
            # 转向按实际扫掠判断，不用前方停车带代替侧向或后侧空间。
            with self._depth_status_lock:
                status = self._depth_status
                age = time.monotonic() - self._depth_status_time
            return bool(status and 0.0 <= age <= 1.5 and status.get('front_obstacle_detected') is True)
        width = float(self.queue_diag_half_width) + float(self.queue_stuck_backup_footprint_padding)
        distance = self._queue_front_obstacle_distance(max_x=0.75, half_width=width)
        if distance is not None:
            return True
        with self._depth_status_lock:
            status = self._depth_status
            age = time.monotonic() - self._depth_status_time
        return bool(status and 0.0 <= age <= 1.5 and status.get('front_obstacle_detected') is True)

    def _queue_front_obstacle_distance(self, max_x=None, half_width=None, min_x=0.05, min_points=1):
        """Return the closest obstacle in the robot's forward center corridor.

        This deliberately uses the validated 2D lidar path. The D435i remains
        diagnostic-only in r3.7 until its ground/self-filtering has passed a
        separate field acceptance test.
        """
        with self._scan_lock:
            scan = self._last_scan
            received_at = getattr(self.server, '_last_scan_time', 0.0)
            if received_at > 0.0:
                scan_age = time.time() - received_at
            else:
                received_mono = getattr(self.server, '_last_scan_monotonic', 0.0)
                scan_age = (
                    time.monotonic() - received_mono
                    if received_mono > 0.0 else float('inf'))
        if scan is None or scan_age > self.queue_stuck_scan_max_age:
            return None

        limit_x = float(max_x if max_x is not None else self.queue_obstacle_replan_distance)
        half_width = float(self.queue_obstacle_front_half_width if half_width is None else half_width)
        closest = None
        count = 0
        angle = float(scan.angle_min)
        for raw_range in scan.ranges:
            if math.isfinite(raw_range) and scan.range_min <= raw_range <= scan.range_max:
                lx = float(raw_range) * math.cos(angle)
                ly = float(raw_range) * math.sin(angle)
                if self.queue_stuck_laser_flip_y:
                    ly = -ly
                x = (
                    self.queue_stuck_laser_offset_x
                    + self.queue_stuck_laser_cos_yaw * lx
                    - self.queue_stuck_laser_sin_yaw * ly
                )
                y = (
                    self.queue_stuck_laser_offset_y
                    + self.queue_stuck_laser_sin_yaw * lx
                    + self.queue_stuck_laser_cos_yaw * ly
                )
                if min_x <= x <= limit_x and abs(y) <= half_width:
                    count += 1
                    closest = x if closest is None else min(closest, x)
            angle += float(scan.angle_increment)
        return closest if count >= min_points else None

    def _cancel_queue_nav_and_wait(self, label, timeout_sec=3.0):
        self._velocity_owner = 'idle'
        deadline = time.monotonic() + max(0.5, float(timeout_sec))
        try:
            self.navigator.cancelTask()
        except Exception as error:
            logger.warning('%s cancel warning: %s', label, error)
        while time.monotonic() < deadline:
            try:
                if self.navigator.isTaskComplete():
                    return True
            except Exception:
                return False
            time.sleep(0.05)
        return False

    def _redispatch_queue_goal(self, idx, total, target_x, target_y, target_theta, reason):
        if not self._cancel_queue_nav_and_wait(
                f'queue_segment_{idx}_{reason}', timeout_sec=3.0):
            return None
        if self._get_state() == self.RobotState.CANCELLING:
            return None
        logger.warning(
            'OBSTACLE_REPLAN segment=%d/%d reason=%s goal=(%.2f, %.2f, %.2f)',
            idx, total, reason, target_x, target_y, target_theta)
        return self._dispatch_nav2_action(
            lambda: self.navigator.goToPoseByPoint(
                float(target_x), float(target_y), float(target_theta)))

    def _wait_dynamic_obstacle_clear(self, idx, total, wait_sec):
        """Stop and give a transient pedestrian a chance to leave."""
        deadline = time.monotonic() + max(0.0, float(wait_sec))
        clear_samples = 0
        while time.monotonic() < deadline:
            if (
                self._cancel_requested.is_set() or
                self._get_state() == self.RobotState.CANCELLING
            ):
                return None
            distance = self._queue_front_obstacle_distance(
                max_x=self.queue_obstacle_emergency_distance)
            if distance is None:
                clear_samples += 1
                if clear_samples >= self.queue_obstacle_clear_samples:
                    logger.info(
                        'DYNAMIC_OBSTACLE_CLEARED segment=%d/%d during %.1fs wait',
                        idx, total, wait_sec)
                    return True
            else:
                clear_samples = 0
            time.sleep(0.10)
        return False

    def _probe_queue_bypass_side(
            self, idx, total, label, probe_yaw, target_x, target_y, target_theta):
        if not self._direct_align_yaw(
                self._normalize_angle(probe_yaw),
                0.08,
                max(12.0, self.queue_stuck_spin_timeout),
                self.queue_final_align_min_speed,
                self.queue_final_align_max_speed,
                f'Queue obstacle {label} probe',
                gain=0.65):
            logger.warning(
                'OBSTACLE_PROBE segment=%d/%d side=%s result=rotation_failed',
                idx, total, label)
            return False

        time.sleep(self.queue_obstacle_probe_settle_sec)
        path_ok = self._queue_target_has_path(target_x, target_y, target_theta)
        front = self._queue_front_obstacle_distance(
            max_x=self.queue_obstacle_emergency_distance)
        logger.warning(
            'OBSTACLE_PROBE segment=%d/%d side=%s path=%s front=%s',
            idx, total, label, path_ok,
            'clear' if front is None else f'{front:.2f}m')
        return bool(path_ok and front is None)

    def _run_queue_obstacle_state_machine(
            self, idx, total, target_x, target_y, target_theta):
        """Deterministic dynamic-obstacle recovery requested by the product.

        STOP -> wait -> probe +90deg -> probe -90deg -> blocked wait. There is
        no blind backup and no alternating relative spin recovery. Probe angles
        are absolute around the heading captured when the blockage was observed.
        """
        if not self.queue_obstacle_state_machine_enabled:
            return False

        if not self._cancel_queue_nav_and_wait(
                f'queue_segment_{idx}_dynamic_obstacle', timeout_sec=3.0):
            return None

        self._stop_direct_cmd()
        cleared = self._wait_dynamic_obstacle_clear(
            idx, total, self.queue_obstacle_dynamic_wait_sec)
        if cleared is None:
            return None
        if cleared:
            return True

        try:
            _, _, blocked_heading = self.navigator.getCurrentPose()
        except Exception as error:
            logger.error('Unable to read blocked heading: %s', error)
            return False

        left_yaw = self._normalize_angle(
            float(blocked_heading) + self.queue_obstacle_probe_yaw)
        if self._probe_queue_bypass_side(
                idx, total, 'left', left_yaw,
                target_x, target_y, target_theta):
            logger.warning('OBSTACLE_BYPASS_SELECTED segment=%d/%d side=left', idx, total)
            return True

        right_yaw = self._normalize_angle(
            float(blocked_heading) - self.queue_obstacle_probe_yaw)
        if self._probe_queue_bypass_side(
                idx, total, 'right', right_yaw,
                target_x, target_y, target_theta):
            logger.warning('OBSTACLE_BYPASS_SELECTED segment=%d/%d side=right', idx, total)
            return True

        # Neither side produced a valid route. Return to the original heading
        # and wait. No more recovery motion is generated until the obstruction
        # actually clears and the planner has a route again.
        self._direct_align_yaw(
            float(blocked_heading),
            0.08,
            max(12.0, self.queue_stuck_spin_timeout),
            self.queue_final_align_min_speed,
            self.queue_final_align_max_speed,
            'Queue obstacle blocked-wait heading restore',
            gain=0.65)
        logger.warning(
            'OBSTACLE_BLOCKED_WAIT segment=%d/%d both probe routes unavailable',
            idx, total)

        next_plan_check = 0.0
        clear_samples = 0
        while True:
            if (
                self._cancel_requested.is_set() or
                self._get_state() == self.RobotState.CANCELLING
            ):
                return None
            front = self._queue_front_obstacle_distance(
                max_x=self.queue_obstacle_emergency_distance)
            if front is None:
                clear_samples += 1
            else:
                clear_samples = 0
            now = time.monotonic()
            if (
                clear_samples >= self.queue_obstacle_clear_samples and
                now >= next_plan_check
            ):
                next_plan_check = now + self.queue_obstacle_blocked_replan_period_sec
                if self._queue_target_has_path(target_x, target_y, target_theta):
                    logger.info(
                        'OBSTACLE_BLOCKED_WAIT_CLEARED segment=%d/%d; replanning original goal',
                        idx, total)
                    return True
            time.sleep(0.10)

    def _run_queue_stuck_recovery(
            self, idx, total, attempt, recovery_count, allow_direct_backup=True):
        """Legacy no-motion fallback.

        r3.7 intentionally removes blind backup/spin from queue-level recovery.
        A stopped robot with a front obstacle is handled by the explicit
        obstacle state machine; a no-obstacle stall only triggers a fresh plan.
        """
        logger.warning(
            'Queue segment %d/%d attempt %d stalled for %.1fs; '
            'requesting no-motion replan %d/%d.',
            idx, total, attempt, self.queue_stuck_timeout,
            recovery_count, self.queue_stuck_max_recoveries)
        try:
            self._cancel_queue_nav_and_wait(
                f'queue_segment_{idx}_passive_stall', timeout_sec=3.0)
            # Keep the global obstacle evidence. Local clearing is allowed only
            # to discard stale controller geometry before a fresh NavToPose.
            self.navigator.clearLocalCostmap()
            time.sleep(0.2)
            return True, False
        except Exception as error:
            logger.error(
                'Queue segment %d/%d passive replan exception: %s',
                idx, total, error)
            return False, False

    def _run_queue_waypoints_sequentially(self, waypoints, allow_structured=True):
        """Run queue goals one-by-one to avoid closed-loop paths confusing local control."""
        total = len(waypoints)
        summary = {
            'total': total,
            'completed': [],
            'failed': [],
            'skipped': [],
            'status': 'running',
        }
        self._set_last_queue_summary(summary)
        consecutive_failures = 0
        for idx, waypoint in enumerate(waypoints, start=1):
            x = float(waypoint['x'])
            y = float(waypoint['y'])
            theta = float(waypoint['theta'])
            tag = waypoint.get('tag')
            if idx == 1:
                cx, cy, _ = self.navigator.getCurrentPose()
                start_dist = self._distance_xy(cx, cy, x, y)
                if start_dist > self.queue_start_max_goal_distance:
                    msg = (
                        f"Queue segment 1/{total} start pose is {start_dist:.2f}m from "
                        f"first goal {tag or 'waypoint_1'} ({x:.2f}, {y:.2f}); "
                        f"current=({cx:.2f}, {cy:.2f})"
                    )
                    if self.queue_start_goal_distance_warn_only:
                        logger.warning(
                            "%s. Continuing because start-distance check is warn-only; "
                            "set initial pose for better accuracy.",
                            msg)
                    else:
                        logger.error(
                            "%s. Set initial pose before queue navigation.", msg)
                        self._mark_pose_untrusted(
                            f"queue_start_far_from_goal: {start_dist:.2f}m to {tag or 'waypoint_1'}")
                        return self.TaskResult.FAILED
            if self._get_state() == self.RobotState.CANCELLING:
                self.navigator.cancelTask()
                return self.TaskResult.CANCELED

            segment_result = self.TaskResult.FAILED
            stuck_recoveries_used = 0
            nav2_failure_recoveries_used = 0
            direct_backup_used = False
            doorway_centering_used = 0
            recovery_retry_budget = 0
            attempt = 1
            segment_odom_baseline = None
            segment_failure_reason = "segment navigation failed"
            while attempt <= self.queue_segment_max_attempts + recovery_retry_budget:
                if not self._wait_queue_segment_idle(idx, total):
                    return self.TaskResult.CANCELED

                max_attempts_for_log = self.queue_segment_max_attempts + recovery_retry_budget
                logger.info(
                    "Queue segment %d/%d attempt %d/%d: navigating directly to (%.2f, %.2f, %.2f)",
                    idx, total, attempt, max_attempts_for_log, x, y, theta
                )
                segment_started_at = time.time()
                segment_odom_baseline = self._snapshot_odom_map_baseline()
                accepted = self._dispatch_nav2_action(
                    lambda: self.navigator.goToPoseByPoint(x, y, theta))
                stuck_recovery_ran = False
                task_failed_by_stuck = False
                tf_recovery_ran = False

                if accepted is None:
                    return self.TaskResult.CANCELED
                if not accepted:
                    logger.warning("Queue segment %d/%d was rejected by Nav2", idx, total)
                    segment_result = self.TaskResult.FAILED
                else:
                    if getattr(self.server, 'layered_recovery_enabled', False):
                        segment_result = self._wait_navigation_with_recovery(x, y, theta)
                    bx, by, btheta = self.navigator.getCurrentPose()
                    stuck_baseline_pose = (float(bx), float(by), float(btheta))
                    stuck_baseline_time = time.time()
                    near_obstacle_since = None
                    far_obstacle_since = None
                    far_replan_done = False
                    while (not getattr(self.server, 'layered_recovery_enabled', False)
                           and not self.navigator.isTaskComplete()):
                        if self._get_state() == self.RobotState.CANCELLING:
                            self.navigator.cancelTask()
                            return self.TaskResult.CANCELED
                        pose_ok, pose_reason = self._check_pose_health()
                        if not pose_ok:
                            recovery_result = self._recover_queue_tf_health(
                                f"queue_segment_{idx}_runtime", pose_reason)
                            if recovery_result == self.TaskResult.CANCELED:
                                return self.TaskResult.CANCELED
                            if recovery_result != self.TaskResult.SUCCEEDED:
                                return self.TaskResult.FAILED
                            segment_result = self.TaskResult.FAILED
                            tf_recovery_ran = True
                            break
                        if not self._maybe_correct_map_pose_from_wheel_odom(
                                f"queue_segment_{idx}_odom_fusion", segment_odom_baseline):
                            return self.TaskResult.FAILED
                        if self._get_state() == self.RobotState.CANCELLING:
                            self.navigator.cancelTask()
                            return self.TaskResult.CANCELED
                        cx, cy, ctheta = self.navigator.getCurrentPose()

                        goal_distance_now = self._distance_xy(cx, cy, x, y)
                        if (
                            self.queue_obstacle_state_machine_enabled and
                            goal_distance_now > self.queue_stuck_goal_distance_skip
                        ):
                            obstacle_now = time.monotonic()
                            front_obstacle = self._queue_front_obstacle_distance(
                                max_x=self.queue_obstacle_replan_distance)
                            if front_obstacle is None:
                                near_obstacle_since = None
                                far_obstacle_since = None
                                far_replan_done = False
                            elif front_obstacle <= self.queue_obstacle_emergency_distance:
                                far_obstacle_since = None
                                if near_obstacle_since is None:
                                    near_obstacle_since = obstacle_now
                                    logger.warning(
                                        'OBSTACLE_EMERGENCY_STOP segment=%d/%d distance=%.2fm',
                                        idx, total, front_obstacle)
                                if obstacle_now - near_obstacle_since >= 0.25:
                                    recovery_ok = self._run_queue_obstacle_state_machine(
                                        idx, total, x, y, theta)
                                    if recovery_ok is None:
                                        return self.TaskResult.CANCELED
                                    if not recovery_ok:
                                        segment_result = self.TaskResult.FAILED
                                        task_failed_by_stuck = True
                                        segment_failure_reason = 'blocked_obstacle'
                                        break
                                    accepted = self._dispatch_nav2_action(
                                        lambda: self.navigator.goToPoseByPoint(x, y, theta))
                                    if accepted is None:
                                        return self.TaskResult.CANCELED
                                    if not accepted:
                                        segment_result = self.TaskResult.FAILED
                                        task_failed_by_stuck = True
                                        segment_failure_reason = 'blocked_obstacle'
                                        break
                                    bx, by, btheta = self.navigator.getCurrentPose()
                                    stuck_baseline_pose = (float(bx), float(by), float(btheta))
                                    stuck_baseline_time = time.time()
                                    near_obstacle_since = None
                                    far_obstacle_since = None
                                    far_replan_done = False
                                    logger.info(
                                        'OBSTACLE_NAV_RESUMED segment=%d/%d after dynamic-obstacle recovery',
                                        idx, total)
                                    continue
                            else:
                                near_obstacle_since = None
                                if front_obstacle <= self.queue_obstacle_replan_distance:
                                    if far_obstacle_since is None:
                                        far_obstacle_since = obstacle_now
                                    if (
                                        not far_replan_done and
                                        obstacle_now - far_obstacle_since >=
                                            self.queue_obstacle_far_persist_sec
                                    ):
                                        logger.info(
                                            'OBSTACLE_AHEAD_FAR segment=%d/%d distance=%.2fm; '
                                            'requesting a fresh global plan',
                                            idx, total, front_obstacle)
                                        if self._queue_target_has_path(x, y, theta):
                                            accepted = self._redispatch_queue_goal(
                                                idx, total, x, y, theta,
                                                reason='far_obstacle_replan')
                                            if accepted is None:
                                                return self.TaskResult.CANCELED
                                            if accepted:
                                                bx, by, btheta = self.navigator.getCurrentPose()
                                                stuck_baseline_pose = (
                                                    float(bx), float(by), float(btheta))
                                                stuck_baseline_time = time.time()
                                                far_replan_done = True
                                                continue
                                        far_replan_done = True
                                else:
                                    far_obstacle_since = None

                        moved = self._distance_xy(cx, cy, stuck_baseline_pose[0], stuck_baseline_pose[1])
                        yaw_moved = abs(self._normalize_angle(ctheta - stuck_baseline_pose[2]))
                        if moved >= self.queue_stuck_min_move or yaw_moved >= self.queue_stuck_min_yaw:
                            stuck_baseline_pose = (float(cx), float(cy), float(ctheta))
                            stuck_baseline_time = time.time()
                        elif self._is_queue_segment_stuck(
                            stuck_baseline_pose, stuck_baseline_time, cx, cy, ctheta, x, y
                        ):
                            self._log_queue_doorway_diagnostic(
                                idx, total, attempt, stuck_recoveries_used + 1,
                                cx, cy, ctheta, x, y, theta,
                                moved, yaw_moved, time.time() - stuck_baseline_time,
                                tag=tag)
                            if stuck_recoveries_used >= self.queue_stuck_max_recoveries:
                                logger.error(
                                    "Queue segment %d/%d remains stuck and recovery budget is exhausted.",
                                    idx, total)
                                self.navigator.cancelTask()
                                segment_result = self.TaskResult.FAILED
                                task_failed_by_stuck = True
                                segment_failure_reason = "blocked_obstacle"
                                break
                            front_blocked = self._queue_front_obstacle_distance(
                                max_x=self.queue_obstacle_replan_distance)
                            # Doorway centering is a geometry assist, not an obstacle
                            # escape. Never let it pre-empt the explicit dynamic
                            # obstacle state machine when the forward corridor is blocked.
                            if (
                                front_blocked is None and
                                doorway_centering_used < self.queue_doorway_centering_max_attempts
                            ):
                                centering_ok = self._run_queue_doorway_centering_assist(
                                    idx, total, attempt, doorway_centering_used + 1,
                                    x, y, theta, tag=tag)
                                if centering_ok:
                                    doorway_centering_used += 1
                                    recovery_retry_budget += 1
                                    segment_result = self.TaskResult.FAILED
                                    stuck_recovery_ran = True
                                    break
                            stuck_recoveries_used += 1
                            if (
                                self.queue_obstacle_state_machine_enabled and
                                front_blocked is not None
                            ):
                                recovery_ok = self._run_queue_obstacle_state_machine(
                                    idx, total, x, y, theta)
                                direct_attempted = False
                            else:
                                recovery_ok, direct_attempted = self._run_queue_stuck_recovery(
                                    idx, total, attempt, stuck_recoveries_used,
                                    allow_direct_backup=False)
                            direct_backup_used = direct_backup_used or direct_attempted
                            if self._get_state() == self.RobotState.CANCELLING:
                                return self.TaskResult.CANCELED
                            if not recovery_ok:
                                logger.error(
                                    "Queue segment %d/%d stuck recovery did not succeed.",
                                    idx, total)
                                segment_result = self.TaskResult.FAILED
                                task_failed_by_stuck = True
                                segment_failure_reason = "blocked_obstacle"
                                break
                            recovery_retry_budget += 1
                            segment_result = self.TaskResult.FAILED
                            stuck_recovery_ran = True
                            break
                        time.sleep(0.5)

                    if (
                        not getattr(self.server, 'layered_recovery_enabled', False) and
                        not stuck_recovery_ran and
                        not task_failed_by_stuck and
                        not tf_recovery_ran
                    ):
                        segment_result = self.navigator.getResult()
                        logger.info(
                            "Queue segment %d/%d attempt %d/%d finished: %s",
                            idx, total, attempt, max_attempts_for_log, segment_result)

                if tf_recovery_ran:
                    attempt += 1
                    if attempt > self.queue_segment_max_attempts:
                        logger.error(
                            "Queue segment %d/%d TF recovered, but segment retry budget %d is exhausted.",
                            idx, total, self.queue_segment_max_attempts)
                        break
                    continue

                if stuck_recovery_ran:
                    attempt += 1
                    continue

                if segment_result == self.TaskResult.SUCCEEDED:
                    break
                if segment_result == self.TaskResult.CANCELED:
                    return self.TaskResult.CANCELED
                if getattr(self.server, 'layered_recovery_enabled', False):
                    segment_failure_reason = (
                        self._navigation_failure or ('NAV2_GOAL_REJECTED', 'Nav2 rejected the goal.'))[1]
                    break
                if task_failed_by_stuck and segment_failure_reason == "blocked_obstacle":
                    break

                elapsed = time.time() - segment_started_at
                path_available = self._queue_target_has_path(x, y, theta)
                can_recover_nav2_failure = (
                    self.queue_nav2_failure_recovery_enabled and
                    nav2_failure_recoveries_used < self.queue_nav2_failure_max_recoveries and
                    elapsed >= self.queue_nav2_failure_min_elapsed and
                    path_available
                )
                if can_recover_nav2_failure:
                    nav2_failure_recoveries_used += 1
                    try:
                        cx, cy, ctheta = self.navigator.getCurrentPose()
                    except Exception:
                        cx, cy, ctheta = x, y, theta
                    self._log_queue_nav2_failure_diagnostic(
                        idx, total, attempt, nav2_failure_recoveries_used,
                        cx, cy, ctheta, x, y, theta, elapsed, segment_result, tag=tag)
                    if doorway_centering_used < self.queue_doorway_centering_max_attempts:
                        centering_ok = self._run_queue_doorway_centering_assist(
                            idx, total, attempt, doorway_centering_used + 1,
                            x, y, theta, tag=tag)
                        if centering_ok:
                            doorway_centering_used += 1
                            recovery_retry_budget += 1
                            attempt += 1
                            continue
                    front_blocked = self._queue_front_obstacle_distance(
                        max_x=self.queue_obstacle_replan_distance)
                    if (
                        self.queue_obstacle_state_machine_enabled and
                        front_blocked is not None
                    ):
                        recovery_ok = self._run_queue_obstacle_state_machine(
                            idx, total, x, y, theta)
                        direct_attempted = False
                    else:
                        recovery_ok, direct_attempted = self._run_queue_stuck_recovery(
                            idx, total, attempt, nav2_failure_recoveries_used,
                            allow_direct_backup=False)
                    direct_backup_used = direct_backup_used or direct_attempted
                    if self._get_state() == self.RobotState.CANCELLING:
                        return self.TaskResult.CANCELED
                    if recovery_ok:
                        recovery_retry_budget += 1
                        attempt += 1
                        continue
                    logger.warning(
                        "Queue segment %d/%d Nav2-failure recovery did not complete; "
                        "stopping queue as blocked_obstacle.",
                        idx, total)
                    segment_failure_reason = "blocked_obstacle"
                    break

                can_retry = (
                    attempt < self.queue_segment_max_attempts and
                    elapsed <= self.queue_segment_early_failure_retry_window and
                    path_available
                )
                if not can_retry:
                    break

                logger.warning(
                    "Queue segment %d/%d failed %.2fs after dispatch but path is available; "
                    "waiting %.1fs and retrying current segment.",
                    idx, total, elapsed, self.queue_segment_retry_delay)
                time.sleep(max(0.0, self.queue_segment_retry_delay))
                attempt += 1

            if segment_result != self.TaskResult.SUCCEEDED:
                consecutive_failures += 1
                if self._queue_skip_or_fail_segment(
                        idx, total, waypoint, segment_result, summary,
                        consecutive_failures, segment_failure_reason):
                    self._set_last_queue_summary(summary)
                    continue
                summary['status'] = 'failed'
                self._set_last_queue_summary(summary)
                return segment_result

            if self.queue_segment_nav_arrival_verify:
                arrival_result = self._verify_queue_segment_xy_arrival(
                    idx, total, x, y, theta, tag=tag)
                if arrival_result != self.TaskResult.SUCCEEDED:
                    logger.warning(
                        "Queue segment %d/%d %s Nav2 success rejected: XY mismatch with tag",
                        idx, total, tag or f"segment_{idx}")
                    attempt += 1
                    if attempt > self.queue_segment_max_attempts + recovery_retry_budget:
                        consecutive_failures += 1
                        if self._queue_skip_or_fail_segment(
                                idx, total, waypoint, self.TaskResult.FAILED, summary,
                                consecutive_failures, "segment XY arrival verify failed"):
                            self._set_last_queue_summary(summary)
                            continue
                        summary['status'] = 'failed'
                        self._set_last_queue_summary(summary)
                        return self.TaskResult.FAILED
                    time.sleep(max(0.0, self.queue_segment_retry_delay))
                    continue

            if not self._maybe_correct_map_pose_from_wheel_odom(
                    f"queue_segment_{idx}_pre_finalize_odom_fusion",
                    segment_odom_baseline):
                consecutive_failures += 1
                if self._queue_skip_or_fail_segment(
                        idx, total, waypoint, self.TaskResult.FAILED, summary,
                        consecutive_failures, "segment localization correction failed"):
                    self._set_last_queue_summary(summary)
                    continue
                summary['status'] = 'failed'
                self._set_last_queue_summary(summary)
                return self.TaskResult.FAILED

            finalize_result = self._finalize_queue_segment_pose(
                idx, total, x, y, theta, tag=tag, waypoint=waypoint)
            if finalize_result != self.TaskResult.SUCCEEDED:
                consecutive_failures += 1
                if self._queue_skip_or_fail_segment(
                        idx, total, waypoint, finalize_result, summary,
                        consecutive_failures, "segment finalization failed"):
                    self._set_last_queue_summary(summary)
                    continue
                summary['status'] = 'failed'
                self._set_last_queue_summary(summary)
                return finalize_result

            if not self._maybe_anchor_queue_segment_pose(
                    idx, total, x, y, theta, tag=tag, waypoint=waypoint):
                consecutive_failures += 1
                if self._queue_skip_or_fail_segment(
                        idx, total, waypoint, self.TaskResult.FAILED, summary,
                        consecutive_failures, "segment anchor failed"):
                    self._set_last_queue_summary(summary)
                    continue
                summary['status'] = 'failed'
                self._set_last_queue_summary(summary)
                return self.TaskResult.FAILED

            if self.queue_segment_refine_enabled and not self.queue_segment_finalize_enabled:
                refine_result = self._maybe_refine_queue_segment_pose(
                    idx, total, (x, y, theta))
                if refine_result != self.TaskResult.SUCCEEDED:
                    consecutive_failures += 1
                    if self._queue_skip_or_fail_segment(
                            idx, total, waypoint, refine_result, summary,
                            consecutive_failures, "segment heading refinement failed"):
                        self._set_last_queue_summary(summary)
                        continue
                    summary['status'] = 'failed'
                    self._set_last_queue_summary(summary)
                    return refine_result

            consecutive_failures = 0
            summary['completed'].append({
                'index': idx,
                'total': total,
                'tag': tag,
                'label': self._queue_waypoint_label(idx, waypoint),
            })
            self._set_last_queue_summary(summary)

        summary['status'] = 'partial_succeeded' if summary['skipped'] else 'succeeded'
        self._set_last_queue_summary(summary)
        if summary['skipped']:
            skipped_labels = ", ".join(item['label'] for item in summary['skipped'])
            logger.warning(
                "Queue navigation completed with skipped patrol waypoint(s): %s",
                skipped_labels)
        return self.TaskResult.SUCCEEDED
