#!/usr/bin/env python3
"""xiaoxin_nav_v2 navigation server.

This module deliberately keeps the HTTP/task API from the deployed server but
replaces the navigation-localization contract:

* Cartographer is mapping-only.
* AMCL owns map->odom during navigation.
* /initialpose is a probabilistic prior, not a Cartographer trajectory reset.
* Localization health is AMCL/TF health; pose-graph drift events do not cancel
  navigation because no pose graph runs in navigation mode.
* Queue-level blind obstacle/stuck recoveries are disabled. Nav2 replans and
  waits for obstacles; the business layer only sequences task poses.
"""

import math
import os
import threading
import time
from collections import deque

import rclpy
from flask import jsonify, request
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_srvs.srv import Empty
#from rcl_interfaces.srv import GetParameters, SetParametersAtomically
#from rclpy.parameter import Parameter

from robot_server.http_server import NavigationServer, RobotState, NAVIGATION_BUILD_ID, logger
from robot_server.localization_health import evaluate_amcl_freshness


def _env_float(name, default):
    try:
        return float(os.environ.get(name, default))
    except (TypeError, ValueError):
        return float(default)


class NavigationServerV2(NavigationServer):
    """NavigationServer compatibility shell with AMCL localization semantics."""

    def __init__(self, *args, **kwargs):
        self.localization_backend = 'amcl'
        self._amcl_lock = threading.RLock()
        self._amcl_samples = deque(maxlen=40)
        self._amcl_seq = 0
        self._amcl_last_monotonic = 0.0
        self._amcl_last_covariance = None
        self._amcl_last_pose = None
        self._amcl_nomotion_update_client = None
        self._amcl_nomotion_update_last = 0.0
        self._startup_dock_prior = None
        self._startup_dock_guard_active = False
        self._startup_dock_drift_reported = False
        self._amcl_bootstrap_lock = threading.Lock()
        self._amcl_bootstrap_thread = None
        self._amcl_bootstrap_generation = None
        self._amcl_bootstrap_state = 'idle'
        self._amcl_bootstrap_monitor_started = False
        self._docking_pose_snapshot = None
        self._docking_pose_restore_on_end = False
        #self._dock_amcl_saved_parameters = None
        #self._dock_amcl_hold = False

        self.amcl_startup_xy_std = _env_float(
            'ROBOT_AMCL_STARTUP_XY_STD', 0.10)
        self.amcl_startup_yaw_std = _env_float(
            'ROBOT_AMCL_STARTUP_YAW_STD', 0.15)
        self.amcl_manual_xy_std = _env_float(
            'ROBOT_AMCL_MANUAL_XY_STD', 0.65)
        self.amcl_manual_yaw_std = _env_float(
            'ROBOT_AMCL_MANUAL_YAW_STD', 0.52)
        self.amcl_ready_xy_std_max = _env_float(
            'ROBOT_AMCL_READY_XY_STD_MAX', 0.45)
        self.amcl_ready_yaw_std_max = _env_float(
            'ROBOT_AMCL_READY_YAW_STD_MAX', 0.40)
        self.amcl_runtime_xy_std_max = _env_float(
            'ROBOT_AMCL_RUNTIME_XY_STD_MAX', 0.80)
        self.amcl_runtime_yaw_std_max = _env_float(
            'ROBOT_AMCL_RUNTIME_YAW_STD_MAX', 0.75)
        # Soft staleness requests an AMCL no-motion refresh but must not, by
        # itself, reject a navigation command.  Hard staleness is a genuine
        # localization liveness failure.
        self.amcl_max_age_sec = _env_float(
            'ROBOT_AMCL_MAX_AGE_SEC', 3.0)
        self.amcl_hard_max_age_sec = _env_float(
            'ROBOT_AMCL_HARD_MAX_AGE_SEC', 15.0)
        self.amcl_refresh_wait_sec = _env_float(
            'ROBOT_AMCL_REFRESH_WAIT_SEC', 3.0)
        self.amcl_refresh_poll_sec = _env_float(
            'ROBOT_AMCL_REFRESH_POLL_SEC', 0.05)
        self.amcl_startup_timeout_sec = _env_float(
            'ROBOT_AMCL_STARTUP_TIMEOUT_SEC', 15.0)
        self.amcl_manual_timeout_sec = _env_float(
            'ROBOT_AMCL_MANUAL_TIMEOUT_SEC', 15.0)
        self.amcl_stable_position_m = _env_float(
            'ROBOT_AMCL_STABLE_POSITION_M', 0.12)
        self.amcl_stable_yaw_rad = _env_float(
            'ROBOT_AMCL_STABLE_YAW_RAD', 0.12)
        self.amcl_post_dock_xy_std = _env_float(
            'ROBOT_AMCL_POST_DOCK_XY_STD', 0.05)
        self.amcl_post_dock_yaw_std = _env_float(
            'ROBOT_AMCL_POST_DOCK_YAW_STD', 0.05)
        self.amcl_post_dock_timeout_sec = _env_float(
            'ROBOT_AMCL_POST_DOCK_TIMEOUT_SEC', 4.0)
        self.amcl_post_dock_max_seed_distance = _env_float(
            'ROBOT_AMCL_POST_DOCK_MAX_SEED_DISTANCE', 0.20)

        super().__init__(*args, **kwargs)

        self.amcl_pose_sub_v2 = self.navigator.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self._amcl_pose_callback_v2,
            20)
        self._amcl_nomotion_update_client = self.navigator.create_client(
            Empty, '/request_nomotion_update')
        #self._amcl_get_parameters = self.navigator.create_client(
        #    GetParameters, '/amcl/get_parameters')
        #self._amcl_set_parameters = self.navigator.create_client(
        #    SetParametersAtomically, '/amcl/set_parameters_atomically')

        # 旧队列运动恢复保持禁用，新分级恢复由任务管理层统一调度；
        # 普通巡检点失败后的继续策略沿用基础配置。
        self.queue_obstacle_state_machine_enabled = False
        self.queue_stuck_recovery_enabled = False
        self.queue_stuck_backup_enabled = False
        self.queue_stuck_direct_backup_enabled = False
        self.queue_nav2_failure_recovery_enabled = False
        self.queue_doorway_centering_enabled = False
        self.queue_segment_anchor_enabled = False
        self.queue_odom_map_fusion_enabled = False
        # 新恢复统一由任务管理层执行，旧队列运动恢复继续关闭。
        self.layered_recovery_enabled = True
        self.post_goal_self_localization_enabled = False
        self.require_depth_obstacles = False

        logger.info(
            'Navigation v2 build: %s; localization=AMCL; '
            'Cartographer=mapping-only; depth=shadow; recovery=task-manager-layered',
            NAVIGATION_BUILD_ID)

    @staticmethod
    def _yaw_from_quaternion(q):
        return math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _amcl_pose_callback_v2(self, msg):
        try:
            covariance = list(msg.pose.covariance)
            x = float(msg.pose.pose.position.x)
            y = float(msg.pose.pose.position.y)
            yaw = self._normalize_angle(
                self._yaw_from_quaternion(msg.pose.pose.orientation))
            var_x = max(0.0, float(covariance[0]))
            var_y = max(0.0, float(covariance[7]))
            var_yaw = max(0.0, float(covariance[35]))
            values = (x, y, yaw, var_x, var_y, var_yaw)
            if not all(math.isfinite(value) for value in values):
                return
            with self._amcl_lock:
                self._amcl_seq += 1
                sample = {
                    'seq': self._amcl_seq,
                    'time': time.monotonic(),
                    'x': x,
                    'y': y,
                    'yaw': yaw,
                    'var_x': var_x,
                    'var_y': var_y,
                    'var_yaw': var_yaw,
                }
                self._amcl_samples.append(sample)
                self._amcl_last_monotonic = sample['time']
                self._amcl_last_covariance = (var_x, var_y, var_yaw)
                self._amcl_last_pose = (x, y, yaw)
            drift = self._startup_dock_drift(sample)
            if drift is not None:
                self._navigation_localization_ready.clear()
                if not self._startup_dock_drift_reported:
                    self._startup_dock_drift_reported = True
                    self._mark_pose_untrusted(
                        f'AMCL drifted {drift:.3f} m from confirmed dock startup pose')
                else:
                    self._pose_trusted.clear()
        except Exception as error:
            logger.warning('Ignoring invalid AMCL pose sample: %s', error)

    def _startup_dock_drift(self, sample):
        """桩位先验在首次导航前应保持与静止 AMCL 位姿一致。"""
        expected = self._startup_dock_prior
        if not self._startup_dock_guard_active or expected is None or sample is None:
            return None
        distance = math.hypot(
            sample['x'] - expected[0], sample['y'] - expected[1])
        return distance if distance > 0.20 else None

    def _release_startup_dock_guard(self):
        if self._startup_dock_guard_active:
            self._startup_dock_guard_active = False
            logger.info('Dock startup pose guard released for navigation')

    def _amcl_snapshot(self):
        with self._amcl_lock:
            if not self._amcl_samples:
                return None
            sample = dict(self._amcl_samples[-1])
        sample['age_sec'] = max(0.0, time.monotonic() - sample['time'])
        sample['std_x'] = math.sqrt(sample['var_x'])
        sample['std_y'] = math.sqrt(sample['var_y'])
        sample['std_yaw'] = math.sqrt(sample['var_yaw'])
        return sample

    def _amcl_covariance_ok(self, sample, startup=False):
        if not sample:
            return False
        xy_limit = (
            self.amcl_ready_xy_std_max if startup
            else self.amcl_runtime_xy_std_max)
        yaw_limit = (
            self.amcl_ready_yaw_std_max if startup
            else self.amcl_runtime_yaw_std_max)
        return (
            sample['std_x'] <= xy_limit and
            sample['std_y'] <= xy_limit and
            sample['std_yaw'] <= yaw_limit)

    def _amcl_runtime_health(self, require_converged=False, refresh_stale=False):
        """Check AMCL/TF health without conflating silence with localization loss.

        AMCL commonly stays quiet while a robot is stationary.  A sample older
        than ``amcl_max_age_sec`` is therefore soft-stale: request a no-motion
        update, optionally wait briefly for it, but keep navigation available
        while covariance and map->base_link TF are healthy.  Only hard staleness
        or an actual covariance/TF failure revokes localization readiness.
        """
        #if getattr(self, '_dock_amcl_hold', False):
        #    return False, 'ArUco docking owns local odometry; AMCL updates are paused'
        process_state = None
        if self.navigation_manager is not None:
            try:
                process_state = self.navigation_manager.get_slam_state().get('state')
            except Exception:
                pass
        if process_state and str(process_state).startswith('MAPPING'):
            return False, f'navigation localization unavailable in {process_state}'

        sample = self._amcl_snapshot()
        if sample is None:
            return False, 'AMCL pose unavailable'
        drift = self._startup_dock_drift(sample)
        if drift is not None:
            return False, f'AMCL drifted {drift:.3f} m from the confirmed dock pose'

        freshness = evaluate_amcl_freshness(
            sample['age_sec'], self.amcl_max_age_sec, self.amcl_hard_max_age_sec)
        if freshness.should_refresh:
            start_seq = int(sample['seq'])
            requested = self._request_amcl_nomotion_update()
            if refresh_stale and (requested or freshness.hard_stale):
                refreshed = self._wait_for_amcl_sample_after(
                    start_seq, self.amcl_refresh_wait_sec)
                if refreshed is not None:
                    sample = refreshed
                    freshness = evaluate_amcl_freshness(
                        sample['age_sec'], self.amcl_max_age_sec,
                        self.amcl_hard_max_age_sec)

        if not freshness.usable:
            return False, freshness.reason
        if not self._amcl_covariance_ok(sample, startup=require_converged):
            return False, (
                'AMCL covariance too large '
                f"(std_x={sample['std_x']:.2f}, std_y={sample['std_y']:.2f}, "
                f"std_yaw={sample['std_yaw']:.2f})")
        base_ok, base_reason = self._check_pose_health()
        if not base_ok:
            return False, base_reason
        if freshness.should_refresh:
            return True, freshness.reason
        return True, 'AMCL and map->base_link TF are healthy'

    def _wait_for_amcl_sample_after(self, start_seq, timeout_sec):
        """在限定时间内重试无运动更新，等待新位姿回调。"""
        deadline = time.monotonic() + max(0.0, float(timeout_sec))
        poll = max(0.01, float(self.amcl_refresh_poll_sec))
        while time.monotonic() < deadline:
            sample = self._amcl_snapshot()
            if sample is not None and int(sample['seq']) > int(start_seq):
                return sample
            self._request_amcl_nomotion_update()
            time.sleep(poll)
        return None

    def _request_amcl_nomotion_update(self):
        """Ask AMCL for a stationary update and report whether it was sent."""
        #if self._dock_amcl_hold:
        #    return False
        client = self._amcl_nomotion_update_client
        now = time.monotonic()
        if client is None or now - self._amcl_nomotion_update_last < 1.0:
            return False
        try:
            if not client.service_is_ready():
                return False
            client.call_async(Empty.Request())
            # Rate-limit only requests that were actually handed to ROS.
            self._amcl_nomotion_update_last = now
            return True
        except Exception as error:
            logger.debug('AMCL no-motion update request failed: %s', error)
            return False

    def _wait_amcl_convergence(
            self, start_seq, timeout_sec, expected_pose=None,
            max_seed_distance=None):
        deadline = time.monotonic() + max(1.0, float(timeout_sec))
        while time.monotonic() < deadline:
            # 静止在充电桩上时，AMCL 不一定会因运动阈值自动连续发布位姿。
            # 主动请求无运动更新，让启动收敛仍然使用多帧一致性判断。
            self._request_amcl_nomotion_update()
            with self._amcl_lock:
                samples = [
                    dict(item) for item in self._amcl_samples
                    if int(item['seq']) > int(start_seq)
                ]
            if len(samples) >= 3:
                recent = samples[-3:]
                latest = recent[-1]
                latest['age_sec'] = max(
                    0.0, time.monotonic() - latest['time'])
                latest['std_x'] = math.sqrt(latest['var_x'])
                latest['std_y'] = math.sqrt(latest['var_y'])
                latest['std_yaw'] = math.sqrt(latest['var_yaw'])
                if self._amcl_covariance_ok(latest, startup=True):
                    ref = recent[-1]
                    position_spread = max(
                        math.hypot(item['x'] - ref['x'], item['y'] - ref['y'])
                        for item in recent)
                    yaw_spread = max(
                        abs(self._normalize_angle(item['yaw'] - ref['yaw']))
                        for item in recent)
                    seed_ok = True
                    if expected_pose is not None and max_seed_distance is not None:
                        seed_ok = (
                            math.hypot(
                                ref['x'] - float(expected_pose[0]),
                                ref['y'] - float(expected_pose[1]))
                            <= float(max_seed_distance))
                    base_ok, _ = self._check_pose_health()
                    if (
                        seed_ok and base_ok and
                        position_spread <= self.amcl_stable_position_m and
                        yaw_spread <= self.amcl_stable_yaw_rad
                    ):
                        return (ref['x'], ref['y'], ref['yaw'])
            time.sleep(0.15)
        return None

    def _publish_amcl_prior(self, x, y, theta, xy_std, yaw_std):
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            try:
                if self.navigator.count_subscribers('initialpose') > 0:
                    break
            except Exception:
                pass
            time.sleep(0.2)
        else:
            return False, 'AMCL /initialpose subscriber unavailable', 0

        with self._amcl_lock:
            start_seq = self._amcl_seq
        self.navigator.setInitialPoseByPointWithCovariance(
            x, y, theta, xy_std=xy_std, yaw_std=yaw_std)
        return True, '', start_seq

    def _current_map_pose_or_none(self):
        try:
            if not self.navigator.tf_buffer.can_transform(
                    'map', 'base_link', rclpy.time.Time()):
                return None
            x, y, yaw = self.navigator.getCurrentPose()
        except Exception as error:
            logger.warning('Docking pose snapshot cannot read map pose: %s', error)
            return None
        if not all(math.isfinite(float(value)) for value in (x, y, yaw)):
            return None
        return (float(x), float(y), float(yaw))

    def _begin_docking_localization(self):
        """记住倒车前的地图位姿。对桩期间里程计打滑不能留给下一次导航。"""
        self._docking_pose_snapshot = None
        self._docking_pose_restore_on_end = True
        self._refresh_docking_pose_snapshot()
        if self._docking_pose_snapshot is not None:
            logger.info(
                'Docking localization snapshot: x=%.3f y=%.3f yaw=%.3f',
                *self._docking_pose_snapshot)
        return True

    def _refresh_docking_pose_snapshot(self):
        if not self._docking_pose_restore_on_end:
            return
        pose = self._current_map_pose_or_none()
        if pose is None:
            return
        self._docking_pose_snapshot = pose

    def _set_docking_pose_restore(self, enabled):
        self._docking_pose_restore_on_end = bool(enabled)

    def _end_docking_localization(self):
        snapshot = self._docking_pose_snapshot
        restore = self._docking_pose_restore_on_end
        self._docking_pose_snapshot = None
        self._docking_pose_restore_on_end = False
        if not restore or snapshot is None:
            return
        logger.warning(
            'Restoring AMCL pose captured before docking reverse: '
            'x=%.3f y=%.3f yaw=%.3f', *snapshot)
        ok, reason, _start_seq = self._publish_amcl_prior(
            snapshot[0], snapshot[1], snapshot[2], 0.20, 0.12)
        if not ok:
            logger.warning('Pre-dock AMCL pose restore failed: %s', reason)

    def _on_docking_charge_confirmed(self, home_pose=None):
        """Best-effort AMCL re-anchor after physical charge contact.

        Final close-range docking intentionally runs in a frozen odom frame so
        live map->odom corrections cannot disturb contact acquisition.  Once
        charge contact is confirmed, however, the robot has acquired a strong
        absolute landmark: it is mechanically seated at the calibrated dock
        pose.  Feed that fact back into AMCL so the map pose and laser overlay
        are consistent again before the next navigation task.

        Charging success must never be revoked because AMCL re-anchoring fails;
        failure only leaves localization untrusted until it recovers.
        """
        self._set_docking_pose_restore(False)
        try:
            dock_pose = None
            if isinstance(home_pose, dict):
                dock_pose = self._dock_startup_pose_from_home_pose(home_pose)
            if dock_pose is None:
                dock_pose = self._resolve_startup_pose()
            if not dock_pose:
                logger.warning(
                    'Post-dock AMCL re-anchor skipped: calibrated dock pose unavailable')
                return False

            expected = (
                float(dock_pose['x']),
                float(dock_pose['y']),
                self._normalize_angle(float(dock_pose.get('theta', 0.0))),
            )
            logger.info(
                'Post-dock AMCL re-anchor started from confirmed charge contact: '
                'x=%.3f y=%.3f yaw=%.3f', *expected)

            self._navigation_localization_ready.clear()
            ok, reason, start_seq = self._publish_amcl_prior(
                expected[0], expected[1], expected[2],
                self.amcl_post_dock_xy_std, self.amcl_post_dock_yaw_std)
            if not ok:
                self._mark_pose_untrusted(
                    f'post-dock AMCL re-anchor publish failed: {reason}')
                logger.warning(
                    'Post-dock AMCL re-anchor could not publish dock prior: %s', reason)
                return False

            stable = self._wait_amcl_convergence(
                start_seq, self.amcl_post_dock_timeout_sec,
                expected_pose=expected,
                max_seed_distance=self.amcl_post_dock_max_seed_distance)
            if stable is None:
                self._mark_pose_untrusted(
                    'post-dock AMCL did not converge around confirmed dock pose')
                logger.warning(
                    'Post-dock AMCL re-anchor did not converge within %.1fs; '
                    'charging remains valid but navigation localization stays untrusted.',
                    self.amcl_post_dock_timeout_sec)
                return False

            self._startup_dock_prior = expected
            self._startup_dock_guard_active = True
            self._startup_dock_drift_reported = False
            self._mark_pose_trusted(
                'AMCL re-anchored from confirmed charging dock contact')
            self._navigation_localization_ready.set()
            logger.info(
                'Post-dock AMCL re-anchor READY: pose=(%.3f, %.3f, %.3f)',
                stable[0], stable[1], stable[2])
            return True
        except Exception as error:
            self._mark_pose_untrusted(
                f'post-dock AMCL re-anchor exception: {error}')
            logger.exception('Post-dock AMCL re-anchor failed')
            return False

    def _start_localization_bootstrap(self):
        if self._localization_bootstrap_started:
            return
        self._localization_bootstrap_started = True
        generation = self._current_localization_generation()
        self._schedule_amcl_bootstrap(generation)
        if not self._amcl_bootstrap_monitor_started:
            self._amcl_bootstrap_monitor_started = True
            threading.Thread(
                target=self._amcl_bootstrap_recovery_loop,
                name='AmclDockBootstrapRecovery',
                daemon=True).start()

    def _startup_dock_prior_still_safe(self):
        task_active = bool(self.task_manager and self.task_manager.active.is_set())
        return self._dock_departure_pending and not task_active and self._get_state() in (
            RobotState.IDLE, RobotState.CHARGING)

    def _schedule_amcl_bootstrap(self, generation):
        if generation != self._current_localization_generation():
            return False
        executor_ok, reason = self._executor_health()
        if not executor_ok:
            self._mark_pose_untrusted(reason, generation)
            self._amcl_bootstrap_state = 'executor_failed'
            return False
        if not self._startup_dock_prior_still_safe():
            self._mark_pose_untrusted(
                'AMCL startup dock prior is no longer safe after robot movement',
                generation)
            self._amcl_bootstrap_state = 'manual_pose_required'
            return False
        with self._amcl_bootstrap_lock:
            if self._amcl_bootstrap_thread is not None and self._amcl_bootstrap_thread.is_alive():
                return False
            self._amcl_bootstrap_generation = generation
            self._amcl_bootstrap_thread = threading.Thread(
                target=self._restore_initial_pose_when_ready,
                args=(generation,),
                name='AmclDockBootstrap',
                daemon=True)
            self._amcl_bootstrap_thread.start()
            return True

    def _on_static_map_ready(self, generation):
        if self._amcl_bootstrap_state == 'waiting_map':
            self._schedule_amcl_bootstrap(generation)

    def _start_pose_restore_for_generation(self, generation):
        return self._schedule_amcl_bootstrap(generation)

    def _amcl_bootstrap_recovery_loop(self):
        """只在明确依赖就绪时恢复，不重复已失败的收敛流程。"""
        while not self._shutdown_requested.wait(0.5):
            if self._executor_failed.is_set():
                return
            if self._navigation_localization_ready.is_set():
                continue
            dependency_ready = False
            if self._amcl_bootstrap_state == 'waiting_map':
                with self._static_map_lock:
                    dependency_ready = (
                        self._static_map_received
                        and self._static_map_received_generation ==
                        self._static_map_expected_generation)
            elif self._amcl_bootstrap_state == 'waiting_initialpose':
                try:
                    dependency_ready = self.navigator.count_subscribers('initialpose') > 0
                except Exception:
                    dependency_ready = False
            if dependency_ready:
                self._schedule_amcl_bootstrap(
                    self._current_localization_generation())

    def _restore_initial_pose_when_ready(self, generation=None):
        """Initialize AMCL from the calibrated dock prior.

        The physical invariant (power-on at charger) is the prior. AMCL is
        allowed to correct that prior inside a local uncertainty cloud; no
        Cartographer trajectory is created or restarted.
        """
        if generation is None:
            generation = self._current_localization_generation()
        if generation != self._current_localization_generation():
            return False
        if not self._startup_dock_prior_still_safe():
            self._amcl_bootstrap_state = 'manual_pose_required'
            self._mark_pose_untrusted(
                'AMCL startup dock prior is no longer safe after robot movement',
                generation)
            return False

        self._amcl_bootstrap_state = 'running'
        self._navigation_localization_ready.clear()
        self._pose_restore_done.clear()
        self._localization_switching.set()
        self._set_localization_mode(
            'amcl_startup_initializing', 'amcl_params.yaml', generation)
        try:
            if not self._wait_static_map_received(
                    self.amcl_startup_timeout_sec, generation):
                executor_ok, executor_reason = self._executor_health()
                with self._static_map_lock:
                    expected_map_generation = self._static_map_expected_generation
                    received_map_generation = self._static_map_received_generation
                if not executor_ok:
                    self._amcl_bootstrap_state = 'executor_failed'
                    self._mark_pose_untrusted(executor_reason, generation)
                    return False
                self._amcl_bootstrap_state = 'waiting_map'
                self._mark_pose_untrusted(
                    'AMCL startup waiting for static map', generation)
                logger.warning(
                    'AMCL startup map wait expired: executor_alive=%s '
                    'localization_generation=%s expected_map_generation=%s '
                    'received_map_generation=%s',
                    self.spin_thread.is_alive(), generation,
                    expected_map_generation, received_map_generation)
                return False

            pose = self._resolve_startup_pose()
            if not pose:
                self._amcl_bootstrap_state = 'missing_dock_prior'
                self._mark_pose_untrusted(
                    'AMCL startup requires dock/tag_0 prior', generation)
                return False
            expected = (
                float(pose['x']), float(pose['y']),
                self._normalize_angle(float(pose['theta'])))
            self._startup_dock_prior = expected
            self._startup_dock_guard_active = True
            self._startup_dock_drift_reported = False
            ok, reason, start_seq = self._publish_amcl_prior(
                expected[0], expected[1], expected[2],
                self.amcl_startup_xy_std, self.amcl_startup_yaw_std)
            if not ok:
                self._amcl_bootstrap_state = (
                    'waiting_initialpose'
                    if 'subscriber unavailable' in reason else 'failed')
                self._mark_pose_untrusted(reason, generation)
                return False

            converged = self._wait_amcl_convergence(
                start_seq,
                self.amcl_startup_timeout_sec,
                expected_pose=expected,
                max_seed_distance=max(0.20, 3.0 * self.amcl_startup_xy_std))
            if converged is None:
                self._amcl_bootstrap_state = 'convergence_failed'
                self._mark_pose_untrusted(
                    'AMCL did not converge from dock prior', generation)
                return False
            if generation != self._current_localization_generation():
                return False

            self._set_localization_mode(
                'amcl_localization', 'amcl_params.yaml', generation)
            self._mark_pose_trusted(
                'AMCL converged from fixed-dock startup prior')
            self._manual_relocalization_required = False
            self._navigation_localization_ready.set()
            self._amcl_bootstrap_state = 'ready'
            logger.info(
                'AMCL startup READY: pose=(%.3f, %.3f, %.3f), '
                'dock prior=(%.3f, %.3f, %.3f)',
                converged[0], converged[1], converged[2],
                expected[0], expected[1], expected[2])
            return True
        finally:
            if generation == self._current_localization_generation():
                self._localization_switching.clear()
                self._pose_restore_done.set()

    def _try_recover_startup_localization_ready(self, context):
        executor_ok, reason = self._executor_health()
        if not executor_ok:
            self._mark_pose_untrusted(reason)
            return False
        if self._navigation_localization_ready.is_set():
            return True
        ok, reason = self._amcl_runtime_health(
            require_converged=True, refresh_stale=True)
        if ok:
            generation = self._current_localization_generation()
            self._set_localization_mode(
                'amcl_localization', 'amcl_params.yaml', generation)
            self._mark_pose_trusted(f'{context}: AMCL localization healthy')
            self._navigation_localization_ready.set()
            return True
        logger.debug('%s: AMCL not ready: %s', context, reason)
        return False

    def _apply_manual_amcl_initial_pose(
            self, x, y, theta, generation, previous_pose):
        self._startup_dock_guard_active = False
        self._startup_dock_prior = None
        self._navigation_localization_ready.clear()
        self._localization_switching.set()
        self._set_localization_mode(
            'manual_initial_pose_pending', 'amcl_params.yaml', generation)
        try:
            ok, reason, start_seq = self._publish_amcl_prior(
                x, y, theta,
                self.amcl_manual_xy_std, self.amcl_manual_yaw_std)
            if not ok:
                raise RuntimeError(reason)
            converged = self._wait_amcl_convergence(
                start_seq,
                self.amcl_manual_timeout_sec,
                expected_pose=(x, y, theta),
                max_seed_distance=max(1.5, 3.0 * self.amcl_manual_xy_std))
            if converged is None:
                raise RuntimeError('AMCL did not converge from manual prior')
            if generation != self._current_localization_generation():
                return
            self._set_localization_mode(
                'amcl_localization', 'amcl_params.yaml', generation)
            self._mark_pose_trusted('manual AMCL relocalization converged')
            self._navigation_localization_ready.set()
            logger.info(
                'Manual AMCL relocalization READY: requested=(%.3f, %.3f, %.3f) '
                'converged=(%.3f, %.3f, %.3f)',
                x, y, theta, converged[0], converged[1], converged[2])
            return
        except Exception as error:
            logger.error('Manual AMCL relocalization failed: %s', error)
            if previous_pose is not None:
                logger.warning(
                    'Rolling AMCL back to previously trusted pose '
                    '(%.3f, %.3f, %.3f)', *previous_pose)
                ok, _, start_seq = self._publish_amcl_prior(
                    previous_pose[0], previous_pose[1], previous_pose[2],
                    0.18, 0.18)
                if ok:
                    restored = self._wait_amcl_convergence(
                        start_seq, 8.0,
                        expected_pose=previous_pose,
                        max_seed_distance=0.8)
                    if restored is not None:
                        self._set_localization_mode(
                            'amcl_localization', 'amcl_params.yaml', generation)
                        self._mark_pose_trusted(
                            'manual AMCL relocalization rolled back safely')
                        self._navigation_localization_ready.set()
                        return
            self._mark_pose_untrusted(
                f'manual AMCL relocalization failed: {error}', generation)
        finally:
            if generation == self._current_localization_generation():
                self._localization_switching.clear()

    def _handle_set_initial_pose(self):
        if self.navigation_manager is not None:
            try:
                process_state = str(
                    self.navigation_manager.get_slam_state().get('state', ''))
            except Exception:
                process_state = ''
            if process_state.startswith('MAPPING'):
                return jsonify({
                    'accepted': False,
                    'error_code': 'MAPPING_ACTIVE',
                    'retryable': True,
                    'message': (
                        'Manual localization is unavailable while Cartographer '
                        'mapping is active or changing state.'),
                    'process_state': process_state,
                }), 409

        data = request.get_json() or {}
        pose = data.get('pose')
        if not pose:
            return jsonify({'error': 'No pose'}), 400

        task_manager = getattr(self, 'task_manager', None)
        task_active = bool(task_manager and task_manager.active.is_set())
        state = self._get_state()
        if task_active or state in (
                RobotState.NAVIGATING, RobotState.CANCELLING,
                RobotState.DOCKING, RobotState.LEAVING_CHARGER):
            return jsonify({
                'accepted': False,
                'error_code': 'ROBOT_TASK_ACTIVE',
                'retryable': True,
                'message': 'Stop the active robot task before relocalization.',
            }), 409
        if self._localization_switching.is_set():
            return jsonify({
                'accepted': False,
                'error_code': 'LOCALIZATION_BUSY',
                'retryable': True,
                'message': 'Localization is already changing state.',
            }), 409

        try:
            x = float(pose['x'])
            y = float(pose['y'])
            theta = self._normalize_angle(float(pose.get('theta', 0.0)))
        except (KeyError, TypeError, ValueError):
            return jsonify({'error': 'Invalid pose'}), 400

        previous_pose = None
        if self._navigation_localization_ready.is_set():
            try:
                candidate = tuple(float(v) for v in self.navigator.getCurrentPose())
                if all(math.isfinite(v) for v in candidate):
                    previous_pose = candidate
            except Exception:
                previous_pose = None

        generation = self._begin_localization_transition(
            'manual_initial_pose_pending', 'amcl_params.yaml')
        threading.Thread(
            target=self._apply_manual_amcl_initial_pose,
            args=(x, y, theta, generation, previous_pose),
            name='ManualAmclRelocalization',
            daemon=True).start()
        return jsonify({
            'status': 'pending',
            'switch_pending': True,
            'backend': 'amcl',
        }), 200

    def _get_localization_status(self):
        process_state = 'UNKNOWN'
        if self.navigation_manager is not None:
            try:
                process_state = str(
                    self.navigation_manager.get_slam_state().get('state', 'UNKNOWN'))
            except Exception:
                pass
        mapping_active = process_state == 'MAPPING'
        mapping_transition = process_state.startswith('MAPPING')
        sample = self._amcl_snapshot()
        mode = self._localization_mode
        if mapping_active:
            mode = 'mapping'
        elif mapping_transition:
            mode = process_state.lower()
        status = {
            'backend': 'amcl',
            'mode': mode,
            'config': 'amcl_params.yaml',
            'switching': self._localization_switching.is_set(),
            'navigation_ready': (
                False if mapping_transition else self._navigation_localization_ready.is_set()),
            'pose_trusted': self._pose_trusted.is_set(),
            'process_state': process_state,
            'startup_state': self._amcl_bootstrap_state,
        }
        executor_ok, executor_reason = self._executor_health()
        status['executor_healthy'] = executor_ok
        if not executor_ok:
            status['executor_error'] = executor_reason
            status['navigation_ready'] = False
            status['pose_trusted'] = False
        drift = self._startup_dock_drift(sample)
        if drift is not None:
            status['navigation_ready'] = False
            status['pose_trusted'] = False
            status['dock_drift_m'] = round(drift, 3)
        if sample:
            status['amcl'] = {
                'age_sec': round(sample['age_sec'], 3),
                'std_x': round(sample['std_x'], 4),
                'std_y': round(sample['std_y'], 4),
                'std_yaw': round(sample['std_yaw'], 4),
                'pose': {
                    'x': sample['x'], 'y': sample['y'], 'theta': sample['yaw']},
            }
        return status

    def _relocalization_diagnostic_snapshot(self):
        sample = self._amcl_snapshot()
        if not sample:
            return {'source': 'amcl', 'matched': None, 'accepted': None}
        return {
            'source': 'amcl',
            'matched': True,
            'accepted': self._navigation_localization_ready.is_set(),
            'reason': 'amcl_covariance',
            'score': None,
            'origin_score': None,
            'correction_distance': None,
            'correction_yaw': None,
            'std_x': sample['std_x'],
            'std_y': sample['std_y'],
            'std_yaw': sample['std_yaw'],
        }

    def _localization_failure_payload(self, context):
        localization = self._get_localization_status()
        process_state = str(localization.get('process_state', ''))
        executor_ok, executor_reason = self._executor_health()
        if not executor_ok:
            code = 'ros_executor_failed'
            message = 'The ROS executor is unavailable.'
            reason = executor_reason
        elif process_state.startswith('MAPPING'):
            code = 'mapping_active'
            message = 'Navigation is unavailable while Cartographer mapping is active.'
            reason = f'mapping mode owns the lidar/map pipeline ({process_state})'
        elif self._localization_switching.is_set():
            code = 'relocalization_pending'
            message = 'AMCL is applying an initial-pose prior.'
            reason = 'AMCL localization transition in progress'
        else:
            ok, health_reason = self._amcl_runtime_health(require_converged=True)
            code = 'startup_localization_pending' if not self._pose_restore_done.is_set() else 'localization_not_ready'
            message = 'AMCL localization is not ready for navigation.'
            reason = health_reason if not ok else 'AMCL readiness has not been committed'
        return {
            'accepted': False,
            'retryable': True,
            'error': 'Robot localization is not ready',
            'error_code': code,
            'message': message,
            'reason': reason,
            'context': context,
            'localization': localization,
            'relocalization': self._relocalization_diagnostic_snapshot(),
        }

    def _check_navigation_pose_health(self, require_good=False):
        healthy, reason = self._amcl_runtime_health(
            require_converged=False, refresh_stale=True)
        return self._nav2_pipeline_health() if healthy else (False, reason)

    def _enforce_pose_health_or_lock(self, context):
        if self._localization_switching.is_set():
            return False
        if not self._navigation_localization_ready.is_set():
            if not self._try_recover_startup_localization_ready(context):
                return False
        ok, reason = self._amcl_runtime_health(
            require_converged=False, refresh_stale=True)
        if not ok:
            self._mark_pose_untrusted(f'{context}: {reason}')
            return False
        if not self._pose_trusted.is_set():
            self._mark_pose_trusted(f'{context}: AMCL health recovered')
        return True

    def _recover_from_pose_drift(self, context):
        """AMCL navigation has no pose-graph drift recovery path.

        Only hard AMCL/TF health failures may stop the current Nav2 action.
        A short transient gets a grace interval first.
        """
        ok, reason = self._amcl_runtime_health(require_converged=False)
        if ok:
            return True
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            time.sleep(0.25)
            ok, reason = self._amcl_runtime_health(require_converged=False)
            if ok:
                return True
        self.navigator.cancelTask()
        self._mark_pose_untrusted(f'{context}: {reason}')
        logger.error('%s: AMCL/TF remained unhealthy; Nav2 canceled: %s', context, reason)
        return False

    def _switch_to_navigation_localization_if_needed(
            self, reason, generation=None, seed_pose=None):
        # Kept only for compatibility with old helper call sites. AMCL is
        # already the continuous navigation localizer and never switches
        # Cartographer trajectory configuration.
        return self._try_recover_startup_localization_ready(reason)
