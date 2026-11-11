import pytest

from robot_server.navigation_data_health import NavigationDataHealth, classify_nav2_fault


def healthy_monitor(monkeypatch):
    from robot_server import navigation_data_health as module
    now = {'value': 100.0}
    monkeypatch.setattr(module.time, 'time', lambda: now['value'])
    monkeypatch.setattr(module.time, 'monotonic', lambda: now['value'])
    monitor = NavigationDataHealth()

    def update():
        for name in ('local', 'global'):
            monitor.map_update(name, now['value'], 0.0)
        monitor.consumer_update({'stamp': now['value'], 'costmap_current': True, 'tf_ready': True})

    update()
    return monitor, now, update


@pytest.mark.parametrize('fault', ['local_map_stale', 'global_map_stale', 'controller_stale',
                                 'controller_tf', 'controller_costmap', 'future_stamp'])
def test_raw_scan_freshness_cannot_override_consumer_failure(monkeypatch, fault):
    monitor, now, update = healthy_monitor(monkeypatch)
    if fault.endswith('_map_stale'):
        name = 'local' if fault.startswith('local') else 'global'
        monitor.map_update(name, 98.0, 98.0)
    elif fault == 'controller_stale':
        monitor.consumer_update({'stamp': 98.0, 'costmap_current': True, 'tf_ready': True})
    else:
        monitor.consumer_update({'stamp': 101.0 if fault == 'future_stamp' else 100.0,
                                 'costmap_current': fault != 'controller_costmap',
                                 'tf_ready': fault != 'controller_tf'})
    assert not monitor.snapshot()['ready']


def test_after_clear_requires_both_maps_and_consumer_to_refresh(monkeypatch):
    monitor, now, update = healthy_monitor(monkeypatch)
    assert monitor.snapshot()['ready']
    assert not monitor.snapshot(after=100.0)['ready']
    now['value'] = 100.5
    monitor.map_update('local', 100.5, 0)
    assert not monitor.snapshot(after=100.0)['ready']
    update()
    assert monitor.snapshot(after=100.0)['ready']


@pytest.mark.parametrize('name', ['local', 'global'])
def test_fresh_map_header_never_overrides_stale_observation_state(monkeypatch, name):
    monitor, now, update = healthy_monitor(monkeypatch)
    monitor.map_update(name, 100.0, 100.0, current=False)
    assert not monitor.snapshot()['ready']


def test_fault_classification_keeps_cause_before_generic_patience_error(monkeypatch):
    monitor, now, update = healthy_monitor(monkeypatch)
    monitor.fault('controller_server', 'Unable to transform robot pose into global plan frame')
    monitor.fault('controller_server', 'Controller patience exceeded')
    assert monitor.failure_kind() == 'data'
    assert not monitor.snapshot()['ready']
    now['value'] += 3
    update()
    monitor.fault('controller_server', 'RegulatedPurePursuitController detected collision ahead!')
    monitor.fault('controller_server', 'Controller patience exceeded')
    assert monitor.failure_kind() == 'obstacle'
    assert monitor.snapshot()['ready']


def test_malformed_consumer_message_never_enables_navigation(monkeypatch):
    monitor, now, update = healthy_monitor(monkeypatch)
    now['value'] += 2
    monitor.consumer_update({'stamp': 'invalid', 'costmap_current': True, 'tf_ready': True})
    assert not monitor.snapshot()['ready']


@pytest.mark.parametrize('text,expected', [
    ('Lookup would require extrapolation into the future', 'data'),
    ('The /scan observation buffer has not been updated', 'data'),
    ('GridBased: failed to create plan, no valid path found.', 'path'),
    ('Control loop missed its desired rate', None)])
def test_log_categories_do_not_treat_every_warning_as_an_obstacle(text, expected):
    assert classify_nav2_fault('controller_server', text) == expected


def test_smoother_collision_is_path_failure_instead_of_system_retry(monkeypatch):
    monitor, now, update = healthy_monitor(monkeypatch)
    monitor.fault('smoother_server', 'Smoothed path leads to a collision at x: 2.633760, y: 0.485354')
    monitor.fault('bt_navigator', 'Goal failed')
    assert monitor.failure_kind() == 'path'
    assert monitor.snapshot()['ready']
