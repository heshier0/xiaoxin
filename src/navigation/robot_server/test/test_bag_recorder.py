"""录包生命周期和容量边界测试，不依赖 ROS 节点或机器人。"""

import importlib.util
import io
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest


SOURCE = Path(__file__).resolve().parents[1] / 'robot_server/bag_recorder.py'
SPEC = importlib.util.spec_from_file_location('standalone_bag_recorder', SOURCE)
bag = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = bag
SPEC.loader.exec_module(bag)


class Process:
    pid = 99999999

    def __init__(self):
        self.returncode = None
        self.stdout = io.StringIO('')

    def poll(self):
        return self.returncode

    def wait(self, timeout):
        self.returncode = 0
        return 0


@pytest.fixture
def recorder(tmp_path, monkeypatch):
    config = bag.RecorderConfig(min_free_bytes=1, ready_timeout=.01)
    instance = bag.BagRecorder(tmp_path, config)
    calls = []

    def spawn(command, **kwargs):
        calls.append(command)
        return Process()

    monkeypatch.setattr(bag.subprocess, 'Popen', spawn)
    monkeypatch.setattr(bag.os, 'killpg', lambda *_: None)
    monkeypatch.setattr(instance, '_wait_ready', lambda _: None)
    monkeypatch.setattr(instance, '_snapshot', lambda _: None)
    monkeypatch.setattr(instance, '_read_output', lambda *_: None)
    monkeypatch.setattr(instance, '_watch', lambda: None)
    yield instance, calls
    instance.close()


def test_whole_queue_reuses_recording_and_keeps_failure_tail(recorder):
    instance, calls = recorder
    path = instance.start('nav_single', {'task_id': 'task-1', 'task_point_name': 'tag_9'})
    instance.stop()
    first_deadline = instance._stop_at
    instance.stop()
    assert instance._stop_at == first_deadline
    assert instance._process.poll() is None

    assert instance.start('nav_single', {'task_point_name': 'tag_10'}) == path
    assert instance._stop_at is None
    assert len(calls) == 1
    instance.result('FAILED', {'reason_code': 'NAVIGATION_FAILED'})
    instance.stop()
    instance._tick()
    assert instance._process is not None
    instance._stop_at = bag.time.monotonic() - 1
    instance._tick()
    manifest = json.loads((Path(path).parent / 'recording.json').read_text())
    assert manifest['state'] == 'closed'
    assert manifest['failed'] is True
    assert manifest['reason'] == 'tail_complete'
    events = [json.loads(line) for line in (Path(path).parent / 'events.jsonl').read_text().splitlines()]
    assert [event['context'].get('task_point_name') for event in events
            if event['event'] == 'start'] == ['tag_9', 'tag_10']


def test_recording_uses_low_priority_lossless_split_and_essential_topics(recorder):
    instance, calls = recorder
    path = instance.start()
    command = calls[0]
    assert command[:4] == ['nice', '-n', '10', 'ros2']
    assert '--compression-mode' not in command
    for option, value in [('--max-bag-duration', '60'),
                          ('--max-bag-size', '100000000')]:
        assert command[command.index(option) + 1] == value
    for topic in ['/foot_state', '/wheel_odom', '/alarm_state', '/ultrasonic_ranges',
                  '/imu/data_nav', '/scan', '/controller_server/navigation_data_health']:
        assert topic in command
    for high_bandwidth in ['/particle_cloud', '/global_costmap/costmap_raw',
                           '/local_costmap/costmap_raw', '/depth_obstacles/points']:
        assert high_bandwidth not in command
    assert '/docking/marker_pose' in command
    assert '/auto_dock/state' in command
    assert '/docking/perception_status' in command
    assert '/docking/status' not in command
    assert '/global_costmap/costmap' not in command
    assert not any(topic in command for topic in bag.RAW_DEPTH_TOPICS)
    qos = json.loads((Path(path).parent / 'qos_overrides.yaml').read_text())
    assert qos['/cmd_vel']['durability'] == 'volatile'
    assert qos['/cmd_vel']['reliability'] == 'best_effort'
    assert qos['/map']['durability'] == 'transient_local'
    assert qos['/tf_static']['durability'] == 'transient_local'


def test_new_hardware_emergency_restarts_tail_but_held_button_does_not(recorder, monkeypatch):
    instance, _ = recorder
    now = [100.0]
    monkeypatch.setattr(bag.time, 'monotonic', lambda: now[0])
    instance.start()
    instance.stop()
    assert instance._stop_at == 400
    now[0] = 200
    instance.emergency(True)
    instance._tick()
    assert instance._stop_at == 500 and instance._manifest['failed']
    now[0] = 300
    instance.emergency(True)
    instance._tick()
    instance.stop()
    assert instance._stop_at == 500
    instance.emergency(False)
    now[0] = 400
    instance.emergency(True)
    instance._tick()
    assert instance._stop_at == 700


def test_default_tail_stops_after_five_minutes(recorder, monkeypatch):
    instance, _ = recorder
    monkeypatch.setenv('ROBOT_NAV_BAG_ENABLED', 'true')
    monkeypatch.delenv('ROBOT_NAV_BAG_TAIL_SEC', raising=False)
    instance.config = bag.RecorderConfig.from_env()
    now = [100.0]
    monkeypatch.setattr(bag.time, 'monotonic', lambda: now[0])
    path = Path(instance.start())
    instance.result('FAILED')
    instance.stop()
    now[0] = 399.9
    instance._tick()
    assert instance._process is not None
    now[0] = 400.0
    instance._tick()
    manifest = json.loads((path.parent / 'recording.json').read_text())
    assert manifest['reason'] == 'tail_complete'


def test_normal_round_closes_on_new_contact_and_successful_return(recorder):
    instance, calls = recorder
    instance.charge(True)
    path = Path(instance.start('nav_single', {'task_kind': 'NAVIGATION'}))
    instance.charge(False)
    instance._tick()
    instance.result('SUCCEEDED', {'task_kind': 'NAVIGATION'})
    instance.stop()
    instance._tick()
    assert instance._process is not None

    instance.start('go_home', {'task_kind': 'RETURN_HOME'})
    instance.charge(True)
    instance._tick()
    assert instance._process is not None
    instance.result('SUCCEEDED', {'task_kind': 'RETURN_HOME'})
    instance.stop()
    instance._tick()
    assert instance._process is None and len(calls) == 1
    manifest = json.loads((path.parent / 'recording.json').read_text())
    assert manifest['reason'] == 'charge_contact' and not manifest['failed']
    events = [json.loads(line)['event'] for line in (path.parent / 'events.jsonl').read_text().splitlines()]
    assert 'dock_departed' in events and 'dock_contact' in events


def test_charge_before_start_is_not_this_round_contact(recorder):
    instance, _ = recorder
    instance.charge(True)
    path = Path(instance.start())
    instance.charge(True)
    instance.result('SUCCEEDED', {'task_kind': 'RETURN_HOME'})
    instance.stop()
    instance._tick()
    assert instance._process is not None
    instance._stop_at = bag.time.monotonic() - 1
    instance._tick()
    manifest = json.loads((path.parent / 'recording.json').read_text())
    assert manifest['reason'] == 'charge_contact_timeout' and manifest['failed']


def test_lost_contact_cannot_close_successful_return(recorder):
    instance, _ = recorder
    instance.start('go_home')
    instance.charge(False)
    instance.charge(True)
    instance._tick()
    instance.charge(False)
    instance.result('SUCCEEDED', {'task_kind': 'RETURN_HOME'})
    instance.stop()
    instance._tick()
    assert instance._process is not None
    instance.charge(True)
    instance._tick()
    assert instance._process is None


def test_abnormal_round_keeps_tail_even_if_charge_contact_returns(recorder):
    instance, _ = recorder
    path = Path(instance.start())
    instance.charge(False)
    instance._tick()
    instance.result('FAILED', {'task_kind': 'RETURN_HOME'})
    instance.stop()
    instance.charge(True)
    instance._tick()
    assert instance._process is not None
    instance._stop_at = bag.time.monotonic() - 1
    instance._tick()
    manifest = json.loads((path.parent / 'recording.json').read_text())
    assert manifest['reason'] == 'tail_complete' and manifest['failed']


def test_ros_signals_do_not_block_on_recorder_lifecycle(recorder):
    import threading

    instance, _ = recorder
    instance.start()
    done = threading.Event()

    def publish_signals():
        instance.charge(False)
        instance.emergency(True)
        done.set()

    with instance._lock:
        thread = threading.Thread(target=publish_signals)
        thread.start()
        assert done.wait(1), 'ROS 回调不应等待正在收尾的录包锁'
    thread.join()
    instance._tick()
    assert instance._departed and instance._manifest['failed']


def make_session(root, name, state='closed', failed=False, started=None):
    path = root / name
    path.mkdir()
    (path / 'payload').write_bytes(b'x' * 2000)
    bag.write_json(path / 'recording.json', {
        'owner': bag.OWNER, 'state': state, 'failed': failed,
        'started_at': bag.time.time() if started is None else started,
        'ended_at': bag.time.time(),
    })
    return path


def test_quota_deletes_success_before_failure_and_protects_active_and_legacy(tmp_path):
    instance = bag.BagRecorder(tmp_path, bag.RecorderConfig(max_bytes=6000, min_free_bytes=1))
    today = bag.datetime.fromtimestamp(bag.time.time()).replace(hour=0, minute=0, second=0).timestamp()
    failed = make_session(tmp_path, 'navbag_failure', failed=True, started=today + 1)
    success = make_session(tmp_path, 'navbag_success', started=today + 2)
    active = make_session(tmp_path, 'navbag_active', state='active', started=today + 3)
    legacy = tmp_path / 'bag_diag_customer_existing'
    legacy.mkdir()
    (legacy / 'important').write_bytes(b'x' * 10000)
    assert instance._prune()
    assert not success.exists()
    assert failed.exists() and active.exists() and legacy.exists()
    instance.close()


def test_retention_never_deletes_unowned_folder_or_symlink(tmp_path):
    instance = bag.BagRecorder(tmp_path, bag.RecorderConfig(max_bytes=1000, min_free_bytes=1))
    foreign = tmp_path / 'navbag_someone_else'
    foreign.mkdir()
    bag.write_json(foreign / 'recording.json', {'owner': 'other', 'state': 'closed'})
    (foreign / 'payload').write_bytes(b'x' * 2000)
    (tmp_path / 'navbag_symlink').symlink_to(foreign, target_is_directory=True)
    assert instance._prune()
    assert foreign.exists() and (foreign / 'payload').exists()
    instance.close()


def test_retention_keeps_today_and_active_bags_across_midnight(tmp_path, monkeypatch):
    now = bag.datetime(2026, 10, 19, 0, 1).timestamp()
    monkeypatch.setattr(bag.time, 'time', lambda: now)
    instance = bag.BagRecorder(tmp_path, bag.RecorderConfig(min_free_bytes=1))
    yesterday = bag.datetime(2026, 10, 18, 23, 59).timestamp()
    old = make_session(tmp_path, 'navbag_yesterday', failed=True, started=yesterday)
    interrupted = make_session(
        tmp_path, 'navbag_interrupted', state='interrupted', started=yesterday)
    today = make_session(tmp_path, 'navbag_today')
    active = make_session(tmp_path, 'navbag_active', state='active', started=yesterday)
    invalid = make_session(tmp_path, 'navbag_invalid')
    bag.write_json(invalid / 'recording.json', {'owner': bag.OWNER, 'state': 'closed'})

    assert instance._prune()
    assert not old.exists() and not interrupted.exists()
    assert today.exists() and active.exists() and invalid.exists()
    bag.write_json(active / 'recording.json', {
        'owner': bag.OWNER, 'state': 'closed', 'started_at': yesterday})
    assert instance._prune()
    assert not active.exists()
    instance.close()


def test_retention_tolerates_concurrent_daily_log_cleanup(tmp_path, monkeypatch):
    instance = bag.BagRecorder(tmp_path, bag.RecorderConfig(min_free_bytes=1))
    path = make_session(tmp_path, 'navbag_yesterday', started=bag.time.time() - 86400)
    remove = bag.shutil.rmtree

    def already_removed(target):
        remove(target)
        raise FileNotFoundError(target)

    monkeypatch.setattr(bag.shutil, 'rmtree', already_removed)
    assert instance._prune()
    assert not path.exists()
    instance.close()


def test_disk_pressure_closes_current_bag_without_deleting_it(recorder, monkeypatch):
    instance, _ = recorder
    path = Path(instance.start())
    monkeypatch.setattr(bag.shutil, 'disk_usage', lambda _: SimpleNamespace(free=0))
    instance._tick()
    assert instance._process is None
    manifest = json.loads((path.parent / 'recording.json').read_text())
    assert manifest['failed'] and manifest['reason'] == 'storage_limit'
    assert path.parent.exists()


def test_no_space_prevents_spawning(recorder, monkeypatch):
    instance, calls = recorder
    monkeypatch.setattr(bag.shutil, 'disk_usage', lambda _: SimpleNamespace(free=0))
    assert instance.start() is None
    assert calls == []


def test_recorder_failure_preserves_session_and_next_point_can_restart(recorder):
    instance, calls = recorder
    old = Path(instance.start())
    instance._process.returncode = 1
    instance._tick()
    manifest = json.loads((old.parent / 'recording.json').read_text())
    assert manifest['failed'] and manifest['reason'] == 'recorder_exited'
    assert instance.start() != str(old)
    assert len(calls) == 2


def test_start_failure_is_logged_and_does_not_escape(recorder, monkeypatch):
    instance, _ = recorder

    def fail(*args, **kwargs):
        raise FileNotFoundError('ros2 not installed')

    monkeypatch.setattr(bag.subprocess, 'Popen', fail)
    assert instance.start() is None
    assert instance._process is None
    manifests = list(instance.directory.glob('navbag_*/recording.json'))
    assert json.loads(manifests[0].read_text())['failed']


def test_other_recorder_cannot_start_in_same_directory(recorder, monkeypatch):
    instance, calls = recorder
    path = instance.start()
    other = bag.BagRecorder(instance.directory, instance.config)
    monkeypatch.setattr(other, '_wait_ready', lambda _: None)
    try:
        assert other.start() is None
        assert len(calls) == 1
        assert instance._process.poll() is None
        assert Path(path).parent.exists()
    finally:
        other.close()


def test_abandoned_recording_is_preserved_as_interrupted(tmp_path):
    path = make_session(tmp_path, 'navbag_interrupted', state='active')
    instance = bag.BagRecorder(tmp_path, bag.RecorderConfig(min_free_bytes=1))
    instance._recover_abandoned_sessions()
    manifest = json.loads((path / 'recording.json').read_text())
    assert manifest['state'] == 'interrupted' and manifest['failed']
    assert (path / 'payload').exists()
    instance.close()


def test_shutdown_flushes_active_recording_immediately(recorder):
    instance, _ = recorder
    path = Path(instance.start())
    instance.close()
    assert instance._process is None
    assert json.loads((path.parent / 'recording.json').read_text())['reason'] == 'shutdown'
    assert instance.start() is None


def test_explicit_disable_and_invalid_environment_do_not_break_navigation(tmp_path, monkeypatch):
    monkeypatch.setenv('ROBOT_NAV_BAG_ENABLED', 'false')
    instance = bag.BagRecorder(tmp_path)
    assert instance.start() is None
    monkeypatch.setenv('ROBOT_NAV_BAG_MAX_BYTES', '-1')
    invalid = bag.BagRecorder(tmp_path)
    assert invalid.start() is None
    assert '配置无效' in invalid.last_error


def test_config_snapshot_copies_installed_files_without_ros_cli(recorder, monkeypatch, tmp_path):
    instance, _ = recorder
    session = tmp_path / 'snapshot'
    session.mkdir()
    prefix = tmp_path / 'install'
    share = prefix / 'share/slam_control'
    (share / 'config').mkdir(parents=True)
    (share / 'params').mkdir()
    (share / 'behavior_trees').mkdir()
    (share / 'config/docking.yaml').write_text('dock: true\n')
    (share / 'params/nav.yaml').write_text('nav: true\n')
    (share / 'behavior_trees/nav.xml').write_text('<root/>\n')
    monkeypatch.setattr(
        bag.subprocess, 'run', lambda *_args, **_kwargs: pytest.fail('不得在导航启动时查询 ROS 参数'))
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(prefix))
    # 绕过 fixture 的空快照实现，直接验证独立模块的方法。
    bag.BagRecorder._snapshot(instance, session)
    assert (session / 'config/sha256.json').exists()
    assert (session / 'config/docking.yaml').read_text() == 'dock: true\n'
    assert (session / 'config/params/nav.yaml').read_text() == 'nav: true\n'


def test_automatic_recording_is_disabled_unless_explicitly_enabled(monkeypatch):
    monkeypatch.delenv('ROBOT_NAV_BAG_ENABLED', raising=False)
    assert not bag.RecorderConfig.from_env().enabled
    monkeypatch.setenv('ROBOT_NAV_BAG_ENABLED', 'true')
    assert bag.RecorderConfig.from_env().enabled


def test_manual_return_from_off_dock_closes_on_new_contact(recorder):
    instance, _ = recorder
    instance.charge(False)
    path = Path(instance.start('go_home', {'task_kind': 'RETURN_HOME'}))
    instance._tick()
    assert not instance._departed
    instance.charge(True)
    instance._tick()
    assert instance._process is not None
    instance.result('SUCCEEDED', {'task_kind': 'RETURN_HOME'})
    instance._tick()
    manifest = json.loads((path.parent / 'recording.json').read_text())
    assert manifest['reason'] == 'charge_contact'
    assert not manifest['failed']
