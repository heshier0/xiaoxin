import logging
import math
import threading
import time

from geometry_msgs.msg import PoseStamped, Twist


logger = logging.getLogger("NavigationTaskManager")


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

    def __getattr__(self, name):
        return getattr(self.server, name)

    def request_allowed(self):
        state = self.server._get_state()
        if state in (
            self.RobotState.NAVIGATING,
            self.RobotState.CANCELLING,
            self.RobotState.DOCKING,
            self.RobotState.LEAVING_CHARGER,
        ):
            return False
        return state in (self.RobotState.IDLE, self.RobotState.CHARGING)

    def start_single(self, pose):
        return self._start_task('SINGLE', pose)

    def start_waypoints(self, queue_request):
        return self._start_task('WAYPOINTS', queue_request)

    def start_go_home(self, pose):
        self.server._set_state(self.RobotState.NAVIGATING)
        self.nav_thread = threading.Thread(
            target=self.run_go_home_task,
            args=(pose,),
            name="GoHomeTask",
        )
        self.nav_thread.start()

    def cancel(self):
        self.server._set_state(self.RobotState.CANCELLING)
        self.server.navigator.cancelTask()
        self.server._stop_bag_record()
        time.sleep(1.0)
        self.server._set_state(self.RobotState.IDLE)

    def _start_task(self, mode, data):
        self.server._set_state(self.RobotState.NAVIGATING)
        self.nav_thread = threading.Thread(
            target=self.run_navigation_task,
            args=(mode, data),
            name=f"NavigationTask-{mode.lower()}",
        )
        self.nav_thread.start()

    def run_navigation_task(self, mode, data):
        server = self.server
        RobotState = self.RobotState
        TaskResult = self.TaskResult

        self.active.set()
        server._set_navigation_phase("nav2")
        nav_result = self.TaskResult.FAILED
        try:
            server._start_bag_record(task_label=f"nav_{mode.lower()}")
            was_charging = (server._get_state() == self.RobotState.CHARGING)
            final_queue_goal = None
            if not server._ensure_undocked():
                server._set_state(self.RobotState.IDLE)
                nav_result = self.TaskResult.FAILED
                return

            if was_charging:
                server._move_clear_of_dock()

            if server._get_internal_state_value() == self.RobotState.LEAVING_CHARGER.value:
                server._set_state(self.RobotState.NAVIGATING)

            if mode == 'SINGLE':
                def _wait_nav_result():
                    while not server.navigator.isTaskComplete():
                        if server._get_state() == self.RobotState.CANCELLING:
                            return None
                        if not server._recover_from_pose_drift("single_navigation_runtime"):
                            return self.TaskResult.FAILED
                        if server._get_state() == self.RobotState.CANCELLING:
                            return None
                        time.sleep(0.5)
                    return server.navigator.getResult()

                nav_result = self.TaskResult.FAILED
                max_attempts = 2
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
                    if not server.navigator.goToPoseByPoint(
                            float(data['x']), float(data['y']), nav_yaw):
                        logger.warning(
                            "Single navigation goal was rejected by Nav2 (attempt %d/%d)",
                            attempt, max_attempts)
                        continue
                    ret = _wait_nav_result()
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
                    return
                final_queue_goal = (
                    prepared_waypoints[-1]['x'],
                    prepared_waypoints[-1]['y'],
                    prepared_waypoints[-1]['theta'],
                )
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
                            goal_theta)
                        if finalize_result != self.TaskResult.SUCCEEDED:
                            x_now, y_now, theta_now = server.navigator.getCurrentPose()
                            goal_dist = server._distance_xy(
                                x_now, y_now, float(data['x']), float(data['y']))
                            yaw_error = abs(server._normalize_angle(goal_theta - float(theta_now)))
                            logger.error(
                                "Single goal finalize failed (%s): dist=%.3f m yaw=%.3f rad "
                                "(tol %.3f m / %.3f rad)",
                                finalize_result,
                                goal_dist,
                                yaw_error,
                                server.single_final_refine_distance,
                                server.single_final_yaw_tolerance)
                            nav_result = self.TaskResult.FAILED
                except Exception as e:
                    logger.warning("Post-success distance validation failed: %s", e)

            if server._get_state() == self.RobotState.CANCELLING:
                nav_result = self.TaskResult.CANCELED

            if (
                mode != 'SINGLE' and
                nav_result == self.TaskResult.SUCCEEDED and
                final_queue_goal is not None and
                server.post_goal_refine_enabled and
                server._get_state() != self.RobotState.CANCELLING
            ):
                server._set_navigation_phase("finalize")
                self._maybe_refine_queue_final_pose(final_queue_goal)

            if nav_result == self.TaskResult.FAILED and server._get_state() != self.RobotState.CANCELLING:
                server._set_manual_relocalization_required(
                    False,
                    "navigation failed; keep auto-localization mode"
                )
                logger.error("Navigation failed; returning to IDLE because robot is stopped.")
                server._set_state(self.RobotState.IDLE)
                return
        except Exception as e:
            logger.exception("Nav task error: %s", e)
            nav_result = self.TaskResult.FAILED
            server._set_state(self.RobotState.IDLE)
        finally:
            server._record_navigation_finished(nav_result, mode=mode)
            self.active.clear()
            server._stop_bag_record()
            server._sync_idle_or_charging_state()

    def run_go_home_task(self, pose: dict):
        server = self.server
        RobotState = self.RobotState
        TaskResult = self.TaskResult

        self.active.set()
        try:
            server._start_bag_record(task_label="go_home")
            if not server._ensure_undocked():
                server._set_state(self.RobotState.IDLE)
                return

            nav_result = self._prepare_home_docking_pose(pose)
            if nav_result == self.TaskResult.CANCELED:
                return

            if nav_result == self.TaskResult.SUCCEEDED and not server.docking_client:
                logger.error("Docking client is unavailable after go-home navigation.")
                server._set_state(self.RobotState.IDLE)
                return

            if nav_result == self.TaskResult.SUCCEEDED and server.docking_client:
                server._set_state(self.RobotState.DOCKING)
                if not self._ensure_home_docking_pose(pose):
                    logger.error("Go-home pose changed before docking; refusing to reverse.")
                    server._set_state(self.RobotState.IDLE)
                    return
                if not server.docking_client.start_docking():
                    logger.error("Failed to call /start_docking service.")
                    server._set_state(self.RobotState.IDLE)
                    return
                t0 = time.time()
                while time.time() - t0 < 60.0:
                    ds = server.docking_client.get_status()
                    if ds == "CHARGING":
                        server._set_state(self.RobotState.CHARGING)
                        return
                    elif ds == "FAILED":
                        logger.error("Docking failed after go-home pose alignment.")
                        server._set_state(self.RobotState.IDLE)
                        return
                    time.sleep(1.0)
                logger.error("Docking did not reach CHARGING within timeout.")
                server._set_state(self.RobotState.IDLE)
            elif nav_result != self.TaskResult.SUCCEEDED:
                logger.error("Go-home navigation failed: %s", nav_result)
                server._set_state(self.RobotState.IDLE)
        except Exception as e:
            logger.exception("GoHome task error: %s", e)
            server._set_state(self.RobotState.IDLE)
        finally:
            self.active.clear()
            server._stop_bag_record()
            if server._get_internal_state_value() != self.RobotState.CHARGING.value:
                server._sync_idle_or_charging_state()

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

        if home_x is not None:
            final_waypoint = prepared[-1]
            if self._distance_xy(final_waypoint['x'], final_waypoint['y'], home_x, home_y) > self.queue_departure_min_distance:
                prepared.append({
                    'x': home_x,
                    'y': home_y,
                    'theta': home_theta if home_theta is not None else final_waypoint['theta'],
                    'tag': 'tag_0',
                })
                logger.info(
                    "Appended home pose tag_0 as final queue destination: home=(%.2f, %.2f, %.2f), total_goals=%d",
                    home_x, home_y, home_theta if home_theta is not None else 0.0, len(prepared)
                )

        # Each tag's stored yaw is part of its task pose and completion check.
        # Route heading may guide travel, but must not replace that required yaw.
        return prepared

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
        self.navigator.goToPoseByPoint(target_x, target_y, target_theta)

        while not self.navigator.isTaskComplete():
            if self._get_state() == self.RobotState.CANCELLING:
                return
            time.sleep(0.5)

        refine_result = self.navigator.getResult()
        logger.info("Queue final pose refinement finished: %s", refine_result)
        if refine_result != self.TaskResult.SUCCEEDED:
            logger.warning("Queue final pose refinement did not succeed: %s", refine_result)

    def _finalize_single_goal_pose(self, target_x, target_y, target_theta):
        """
        After Nav2 NavigateToPose succeeds, tighten XY first and then converge
        target yaw with low-rate cmd_vel. Nav2 Spin is disabled by default because
        its residual yaw can still exceed the tag completion tolerance.
        """
        deadline = time.time() + max(8.0, float(self.single_final_refine_timeout))
        stable_since = None

        while time.time() < deadline:
            if self._get_state() == self.RobotState.CANCELLING:
                self._stop_direct_cmd()
                return self.TaskResult.CANCELED

            x_now, y_now, theta_now = self.navigator.getCurrentPose()
            dist_now = self._distance_xy(float(x_now), float(y_now), float(target_x), float(target_y))
            yaw_now = abs(self._normalize_angle(float(target_theta) - float(theta_now)))

            if dist_now > 0.80:
                logger.error(
                    "Single goal finalize aborted: robot %.3fm from target (> 0.80m)",
                    dist_now)
                return self.TaskResult.FAILED

            in_xy = dist_now <= self.single_final_refine_distance
            in_yaw = yaw_now <= self.single_final_yaw_tolerance

            if in_xy and in_yaw:
                if stable_since is None:
                    stable_since = time.time()
                elif time.time() - stable_since >= SINGLE_FINAL_STABLE_HOLD_SEC:
                    logger.info(
                        "Single goal pose finalized: dist=%.3f m yaw=%.3f rad hold=%.1fs",
                        dist_now, yaw_now, SINGLE_FINAL_STABLE_HOLD_SEC)
                    return self.TaskResult.SUCCEEDED
                time.sleep(0.12)
                continue

            if in_xy and yaw_now > self.single_final_yaw_tolerance:
                aligned = self._direct_align_yaw(
                    float(target_theta),
                    self.single_final_yaw_tolerance,
                    min(12.0, max(4.0, yaw_now / 0.05 + 4.0)),
                    self.single_final_align_min_speed,
                    self.single_final_align_max_speed,
                    "Single goal slow yaw",
                    gain=self.single_final_direct_yaw_gain)
                x_check, y_check, theta_check = self.navigator.getCurrentPose()
                dist_check = self._distance_xy(
                    float(x_check), float(y_check), float(target_x), float(target_y))
                yaw_check = abs(self._normalize_angle(float(target_theta) - float(theta_check)))
                if dist_check <= self.single_final_refine_distance and yaw_check <= self.single_final_yaw_tolerance:
                    logger.info(
                        "Single goal accepted after yaw alignment: "
                        "dist=%.3f m yaw=%.3f rad aligned=%s",
                        dist_check, yaw_check, aligned)
                    self._stop_direct_cmd()
                    return self.TaskResult.SUCCEEDED
                logger.warning(
                    "Single goal yaw alignment still outside tolerance: "
                    "dist=%.3f m yaw=%.3f rad aligned=%s (tol %.3f m / %.3f rad)",
                    dist_check,
                    yaw_check,
                    aligned,
                    self.single_final_refine_distance,
                    self.single_final_yaw_tolerance)
                time.sleep(0.12)
                continue

            stable_since = None

            if not in_xy:
                logger.info(
                    "Single goal XY tighten: dist=%.3f m -> Nav2 (%.2f, %.2f) target_yaw=%.3f",
                    dist_now, target_x, target_y, float(target_theta))
                if not self.navigator.goToPoseByPoint(
                        float(target_x), float(target_y), float(target_theta)):
                    logger.warning("Single goal position-tighten goal rejected by Nav2")
                    return self.TaskResult.FAILED
                nav_wait = self._wait_current_task_result(
                    "single_goal_xy_finalize",
                    timeout_sec=self.single_final_nav_wait_timeout,
                    drift_recovery=True)
                if nav_wait == self.TaskResult.CANCELED:
                    return self.TaskResult.CANCELED
                if nav_wait == self.TaskResult.SUCCEEDED:
                    x_check, y_check, theta_check = self.navigator.getCurrentPose()
                    dist_check = self._distance_xy(
                        float(x_check), float(y_check), float(target_x), float(target_y))
                    yaw_check = abs(self._normalize_angle(float(target_theta) - float(theta_check)))
                    logger.info(
                        "Single goal finalized by Nav2 final-goal success: "
                        "dist=%.3f m yaw=%.3f rad (server tol %.3f m / %.3f rad)",
                        dist_check,
                        yaw_check,
                        self.single_final_refine_distance,
                        self.single_final_yaw_tolerance)
                    return self.TaskResult.SUCCEEDED
                if nav_wait != self.TaskResult.SUCCEEDED:
                    logger.warning(
                        "Single goal XY tighten Nav2 finished with %s; re-measuring pose",
                        nav_wait)
                time.sleep(0.15)
                continue

            if self.single_final_use_nav2_spin and yaw_now > max(
                    self.single_final_yaw_tolerance, SINGLE_FINAL_MIN_SPIN_DELTA):
                yaw_delta = self._normalize_angle(float(target_theta) - float(theta_now))
                spin_timeout = max(8.0, min(25.0, abs(yaw_delta) / 0.25 + 6.0))
                logger.info(
                    "Single goal optional Nav2 spin: delta=%.3f rad timeout=%.1fs",
                    yaw_delta, spin_timeout)
                if not self.navigator.spin(
                        spin_dist=float(yaw_delta),
                        time_allowance=int(math.ceil(spin_timeout))):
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
            self.single_final_refine_distance,
            self.single_final_yaw_tolerance)
        self._stop_direct_cmd()
        return self.TaskResult.FAILED

    def _wait_current_task_result(self, context, timeout_sec=None, drift_recovery=True):
        start_time = time.time()
        while not self.navigator.isTaskComplete():
            if self._get_state() == self.RobotState.CANCELLING:
                return self.TaskResult.CANCELED
            if drift_recovery and not self._recover_from_pose_drift(context):
                return self.TaskResult.FAILED
            if timeout_sec is not None and time.time() - start_time > timeout_sec:
                logger.warning("%s timed out after %.1fs; cancelling current action.", context, timeout_sec)
                self.navigator.cancelTask()
                return self.TaskResult.FAILED
            time.sleep(0.5)
        return self.navigator.getResult()

    def _publish_direct_cmd(self, linear_x=0.0, angular_z=0.0):
        cmd = Twist()
        cmd.linear.x = float(linear_x)
        cmd.angular.z = float(angular_z)
        self.cmd_vel_pub.publish(cmd)

    def _stop_direct_cmd(self):
        for _ in range(3):
            self._publish_direct_cmd()
            time.sleep(0.05)

    def _direct_align_yaw(
        self,
        target_theta,
        yaw_tolerance,
        timeout_sec,
        min_speed,
        max_speed,
        label,
        gain=0.8,
    ):
        deadline = time.time() + max(1.0, float(timeout_sec))
        stable_count = 0
        last_yaw_error = None

        logger.warning(
            "%s direct yaw alignment started: target=%.3f rad tol=%.3f rad gain=%.2f",
            label,
            target_theta,
            yaw_tolerance,
            float(gain))

        while time.time() < deadline:
            if self._get_state() == self.RobotState.CANCELLING:
                self._stop_direct_cmd()
                return False

            _, _, current_theta = self.navigator.getCurrentPose()
            yaw_delta = self._normalize_angle(target_theta - current_theta)
            last_yaw_error = abs(yaw_delta)

            if last_yaw_error <= yaw_tolerance:
                stable_count += 1
                self._publish_direct_cmd()
                if stable_count >= 3:
                    self._stop_direct_cmd()
                    logger.info(
                        "%s direct yaw alignment verified: yaw=%.3f rad",
                        label,
                        last_yaw_error)
                    return True
                time.sleep(0.1)
                continue

            stable_count = 0
            angular = float(gain) * yaw_delta
            angular = max(
                -float(max_speed),
                min(float(max_speed), angular))
            if abs(angular) < float(min_speed):
                angular = math.copysign(float(min_speed), yaw_delta)
            self._publish_direct_cmd(0.0, angular)
            time.sleep(0.1)

        self._stop_direct_cmd()
        logger.error(
            "%s direct yaw alignment timed out: last_yaw=%.3f rad",
            label,
            last_yaw_error if last_yaw_error is not None else float('nan'))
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

    def _prepare_home_docking_pose(self, pose):
        target_x = float(pose['x'])
        target_y = float(pose['y'])
        target_theta = self._normalize_angle(float(pose.get('theta', 0.0)))
        approach_x, approach_y, approach_theta = self._home_dock_approach_pose(pose)
        attempts = self.home_dock_approach_retries + 1 if self.home_dock_approach_enabled else 1

        for attempt in range(1, attempts + 1):
            if self._get_state() == self.RobotState.CANCELLING:
                self.navigator.cancelTask()
                return self.TaskResult.CANCELED

            if self.home_dock_approach_enabled:
                logger.info(
                    "Go-home docking approach %d/%d: virtual approach=(%.2f, %.2f, %.2f), "
                    "target=(%.2f, %.2f, %.2f)",
                    attempt, attempts,
                    approach_x, approach_y, approach_theta,
                    target_x, target_y, target_theta)
                if not self.navigator.goToPoseByPoint(
                        approach_x, approach_y, approach_theta,
                        behavior_tree=self.go_home_behavior_tree):
                    logger.error("Go-home virtual approach goal was rejected by Nav2.")
                    return self.TaskResult.FAILED
                approach_result = self._wait_current_task_result(
                    f"go_home_virtual_approach_{attempt}",
                    timeout_sec=self.home_dock_approach_timeout)
                if approach_result == self.TaskResult.CANCELED:
                    return self.TaskResult.CANCELED
                if approach_result != self.TaskResult.SUCCEEDED:
                    logger.warning(
                        "Go-home virtual approach %d/%d did not succeed: %s",
                        attempt, attempts, approach_result)
                    if attempt >= attempts:
                        return self.TaskResult.FAILED
                    continue

            logger.info(
                "Go-home docking final approach %d/%d: target=(%.2f, %.2f, %.2f)",
                attempt, attempts, target_x, target_y, target_theta)
            if not self.navigator.goToPoseByPoint(
                    target_x, target_y, target_theta,
                    behavior_tree=self.go_home_behavior_tree):
                logger.error("Go-home docking final goal was rejected by Nav2.")
                return self.TaskResult.FAILED
            final_result = self._wait_current_task_result(
                f"go_home_docking_final_{attempt}",
                timeout_sec=self.home_dock_final_timeout)
            if final_result == self.TaskResult.CANCELED:
                return self.TaskResult.CANCELED
            if final_result != self.TaskResult.SUCCEEDED:
                logger.warning(
                    "Go-home docking final approach %d/%d did not succeed: %s",
                    attempt, attempts, final_result)
                if attempt >= attempts:
                    return self.TaskResult.FAILED
                continue

            if self._ensure_home_docking_pose(pose):
                return self.TaskResult.SUCCEEDED

            if attempt < attempts:
                logger.warning(
                    "Go-home docking pose still outside tolerance after final approach %d/%d; "
                    "returning to virtual approach and retrying.",
                    attempt, attempts)

        return self.TaskResult.FAILED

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
                if not self.navigator.goToPoseByPoint(
                        target_x, target_y, target_theta,
                        behavior_tree=self.go_home_behavior_tree):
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
            if not self.navigator.spin(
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

        if not self.navigator.spin(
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
        except Exception as e:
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
            scan_age = time.time() - self._last_scan_time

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

    def _finalize_queue_segment_pose(self, idx, total, target_x, target_y, target_theta, tag=None):
        """
        Nav2 may report success after XY-only convergence. Hold each queue segment
        until commanded XY and yaw are both within tolerance before advancing.
        """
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

    def _finalize_queue_segment_pose_impl(self, idx, total, target_x, target_y, target_theta, tag=None):
        tag_label = tag or f"segment_{idx}"
        deadline = time.time() + self.queue_segment_final_timeout
        stable_since = None

        while time.time() < deadline:
            if self._get_state() == self.RobotState.CANCELLING:
                self._stop_direct_cmd()
                return self.TaskResult.CANCELED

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
                    stable_since = time.time()
                elif time.time() - stable_since >= self.queue_segment_final_stable_hold:
                    logger.info(
                        "Queue segment %d/%d %s finalized: dist=%.3f m yaw=%.3f rad hold=%.1fs",
                        idx, total, tag_label, dist_now, yaw_now,
                        self.queue_segment_final_stable_hold)
                    self._stop_direct_cmd()
                    return self.TaskResult.SUCCEEDED
                time.sleep(0.12)
                continue

            if in_xy and yaw_now > self.queue_segment_final_yaw_tolerance:
                aligned = self._direct_align_yaw(
                    float(target_theta),
                    self.queue_segment_final_yaw_tolerance,
                    min(10.0, max(4.0, yaw_now / 0.05 + 3.0)),
                    self.single_final_align_min_speed,
                    self.single_final_align_max_speed,
                    f"Queue segment {idx}/{total} {tag_label} yaw",
                    gain=self.single_final_direct_yaw_gain)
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
                        "Queue segment %d/%d %s accepted after yaw alignment: "
                        "dist=%.3f m yaw=%.3f rad",
                        idx, total, tag_label, dist_check, yaw_check)
                    self._stop_direct_cmd()
                    return self.TaskResult.SUCCEEDED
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
                if not self.navigator.goToPoseByPoint(
                        float(target_x), float(target_y), float(target_theta)):
                    logger.warning(
                        "Queue segment %d/%d %s position-tighten goal rejected by Nav2",
                        idx, total, tag_label)
                    return self.TaskResult.FAILED
                nav_wait = self._wait_current_task_result(
                    f"queue_segment_{idx}_xy_finalize",
                    timeout_sec=self.single_final_nav_wait_timeout,
                    drift_recovery=True)
                if nav_wait == self.TaskResult.CANCELED:
                    return self.TaskResult.CANCELED
                if nav_wait != self.TaskResult.SUCCEEDED:
                    logger.warning(
                        "Queue segment %d/%d %s XY tighten finished with %s",
                        idx, total, tag_label, nav_wait)
                time.sleep(0.15)
                continue

            align_budget = min(
                18.0,
                max(4.0, deadline - time.time(), yaw_now / 0.05 + 4.0))
            self._direct_align_yaw(
                float(target_theta),
                self.queue_segment_final_yaw_tolerance,
                align_budget,
                self.single_final_align_min_speed,
                self.single_final_align_max_speed,
                f"Queue segment {idx}/{total} {tag_label} yaw",
                gain=self.single_final_direct_yaw_gain)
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

    def _verify_queue_segment_xy_arrival(self, idx, total, target_x, target_y, tag=None):
        """After Nav2 success, reject only large XY drift; yaw is handled in finalize."""
        try:
            x_now, y_now, _theta_now = self.navigator.getCurrentPose()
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

    def _wait_for_queue_recovery_scan(self, after_time, timeout=0.8):
        deadline = time.time() + max(0.0, timeout)
        while time.time() < deadline:
            with self._scan_lock:
                scan_time = self._last_scan_time
            if scan_time >= after_time:
                return True
            time.sleep(0.05)
        return False

    def _queue_recovery_spin_delta(self, recovery_count):
        spin_dist = self.queue_stuck_post_backup_spin_dist or self.queue_stuck_spin_dist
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

    def _run_queue_stuck_recovery(self, idx, total, attempt, recovery_count):
        logger.warning(
            "Queue segment %d/%d attempt %d stuck for %.1fs; running recovery %d/%d.",
            idx,
            total,
            attempt,
            self.queue_stuck_timeout,
            recovery_count,
            self.queue_stuck_max_recoveries)
        try:
            self.navigator.cancelTask()
            cancel_deadline = time.time() + 3.0
            while not self.navigator.isTaskComplete() and time.time() < cancel_deadline:
                time.sleep(0.1)

            self.navigator.clearAllCostmaps()
            time.sleep(0.2)

            backup_ok = False
            backup_timeout = self.queue_stuck_backup_timeout
            if self.queue_stuck_backup_dist > 0.0 and self.queue_stuck_backup_speed > 0.0:
                expected_backup_time = self.queue_stuck_backup_dist / self.queue_stuck_backup_speed
                backup_timeout = min(self.queue_stuck_backup_timeout, expected_backup_time + 2.0)
            if self.queue_stuck_backup_dist > 0.0 and self.navigator.backup(
                backup_dist=self.queue_stuck_backup_dist,
                backup_speed=self.queue_stuck_backup_speed,
                time_allowance=int(math.ceil(backup_timeout))
            ):
                backup_result = self._wait_current_task_result(
                    f"queue_segment_{idx}_stuck_backup",
                    timeout_sec=backup_timeout,
                    drift_recovery=False)
                backup_ok = backup_result == self.TaskResult.SUCCEEDED
                logger.info(
                    "Queue segment %d/%d stuck backup result: %s (timeout=%.1fs)",
                    idx, total, backup_result, backup_timeout)
            else:
                logger.warning("Queue segment %d/%d stuck backup was rejected", idx, total)

            if backup_ok:
                scan_ready = self._wait_for_queue_recovery_scan(after_time=time.time(), timeout=0.8)
                if not scan_ready:
                    logger.warning(
                        "Queue segment %d/%d did not receive a fresh scan after backup; recovery spin may alternate.",
                        idx, total)

            spin_ok = False
            spin_delta, spin_reason = self._queue_recovery_spin_delta(recovery_count)
            should_spin = (
                abs(spin_delta) > 0.0 and
                (backup_ok or self.queue_stuck_spin_dist > 0.0)
            )
            if should_spin:
                logger.info(
                    "Queue segment %d/%d recovery spin %.2f rad after backup=%s: %s",
                    idx, total, spin_delta, backup_ok, spin_reason)
                if self.navigator.spin(
                    spin_dist=float(spin_delta),
                    time_allowance=int(math.ceil(self.queue_stuck_spin_timeout))
                ):
                    spin_result = self._wait_current_task_result(
                        f"queue_segment_{idx}_stuck_spin",
                        timeout_sec=self.queue_stuck_spin_timeout,
                        drift_recovery=False)
                    spin_ok = spin_result == self.TaskResult.SUCCEEDED
                    logger.info(
                        "Queue segment %d/%d stuck spin result: %s",
                        idx, total, spin_result)
                else:
                    logger.warning("Queue segment %d/%d stuck spin was rejected", idx, total)

            self.navigator.clearAllCostmaps()
            time.sleep(max(0.0, self.queue_segment_retry_delay))
            return backup_ok or spin_ok
        except Exception as e:
            logger.error("Queue segment %d/%d stuck recovery exception: %s", idx, total, e)
            try:
                self.navigator.cancelTask()
            except Exception:
                pass
            return False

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
            doorway_centering_used = 0
            recovery_retry_budget = 0
            attempt = 1
            segment_odom_baseline = None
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
                accepted = self.navigator.goToPoseByPoint(x, y, theta)
                stuck_recovery_ran = False
                task_failed_by_stuck = False

                if not accepted:
                    logger.warning("Queue segment %d/%d was rejected by Nav2", idx, total)
                    segment_result = self.TaskResult.FAILED
                else:
                    bx, by, btheta = self.navigator.getCurrentPose()
                    stuck_baseline_pose = (float(bx), float(by), float(btheta))
                    stuck_baseline_time = time.time()
                    while not self.navigator.isTaskComplete():
                        if self._get_state() == self.RobotState.CANCELLING:
                            self.navigator.cancelTask()
                            return self.TaskResult.CANCELED
                        if not self._recover_from_pose_drift(f"queue_segment_{idx}_runtime"):
                            return self.TaskResult.FAILED
                        if not self._maybe_correct_map_pose_from_wheel_odom(
                                f"queue_segment_{idx}_odom_fusion", segment_odom_baseline):
                            return self.TaskResult.FAILED
                        if self._get_state() == self.RobotState.CANCELLING:
                            self.navigator.cancelTask()
                            return self.TaskResult.CANCELED
                        cx, cy, ctheta = self.navigator.getCurrentPose()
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
                                break
                            if doorway_centering_used < self.queue_doorway_centering_max_attempts:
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
                            recovery_ok = self._run_queue_stuck_recovery(
                                idx, total, attempt, stuck_recoveries_used)
                            if not recovery_ok:
                                logger.error(
                                    "Queue segment %d/%d stuck recovery did not succeed.",
                                    idx, total)
                                segment_result = self.TaskResult.FAILED
                                task_failed_by_stuck = True
                                break
                            recovery_retry_budget += 1
                            segment_result = self.TaskResult.FAILED
                            stuck_recovery_ran = True
                            break
                        time.sleep(0.5)

                    if not stuck_recovery_ran and not task_failed_by_stuck:
                        segment_result = self.navigator.getResult()
                        logger.info(
                            "Queue segment %d/%d attempt %d/%d finished: %s",
                            idx, total, attempt, max_attempts_for_log, segment_result)

                if stuck_recovery_ran:
                    attempt += 1
                    continue

                if segment_result == self.TaskResult.SUCCEEDED:
                    break
                if segment_result == self.TaskResult.CANCELED:
                    return self.TaskResult.CANCELED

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
                    recovery_ok = self._run_queue_stuck_recovery(
                        idx, total, attempt, nav2_failure_recoveries_used)
                    if recovery_ok:
                        recovery_retry_budget += 1
                        attempt += 1
                        continue
                    logger.warning(
                        "Queue segment %d/%d Nav2-failure recovery did not complete; "
                        "falling back to normal segment failure handling.",
                        idx, total)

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
                        consecutive_failures, "segment navigation failed"):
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
                idx, total, x, y, theta, tag=tag)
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
                    idx, total, x, y, theta, tag=tag):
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
