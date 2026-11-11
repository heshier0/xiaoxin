import pytest
from geometry_msgs.msg import Twist

from slam_control.velocity_command_mux import (
    VelocityCommandMux,
    select_source,
    validate_unique_topics,
)


def _source(priority, stamp, message):
    return {'priority': priority, 'stamp': stamp, 'message': message}


def test_escape_uses_only_alignment_channel_and_requires_fresh_authority():
    node = object.__new__(VelocityCommandMux)
    node._owner = 'escape'
    node._owner_time = 100.0
    assert node._allowed_sources(100.2) == {'alignment'}
    assert node._allowed_sources(100.7) == set()


def test_velocity_command_mux_priority_and_timeout():
    sources = {
        'controller': _source(10, 10.0, 'controller'),
        'recovery': _source(20, 10.3, 'recovery'),
        'alignment': _source(30, 10.2, 'alignment'),
    }

    assert select_source(sources, 10.3, 0.5) == ('alignment', 'alignment')
    assert select_source(sources, 10.75, 0.5) == ('recovery', 'recovery')
    assert select_source(sources, 10.9, 0.5) == (None, None)


def test_velocity_command_mux_rejects_self_subscription():
    topics = {
        'controller': '/cmd_vel_controller',
        'recovery': '/cmd_vel_recovery',
        'alignment': '/cmd_vel_nav',
        'output': '/cmd_vel_nav',
    }

    with pytest.raises(ValueError):
        validate_unique_topics(topics)


class _RecordingPublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class _Logger:
    def info(self, _message):
        pass


def test_velocity_command_mux_publishes_idle_zero_once():
    node = object.__new__(VelocityCommandMux)
    node.sources = {
        'controller': _source(10, float('-inf'), Twist()),
        'recovery': _source(20, float('-inf'), Twist()),
        'alignment': _source(30, float('-inf'), Twist()),
    }
    node.source_timeout = 0.5
    node._last_source = 'controller'
    node._owner = 'controller'
    import time
    node._owner_time = time.monotonic()
    node._publisher = _RecordingPublisher()
    node.get_logger = lambda: _Logger()

    node._publish()
    node._publish()

    assert len(node._publisher.messages) == 1
    assert node._publisher.messages[0].linear.x == 0.0
    assert node._publisher.messages[0].angular.z == 0.0


def test_owner_change_discards_alignment_and_blocks_unauthorized_sources():
    import time
    node = object.__new__(VelocityCommandMux)
    node.sources = {name: _source(priority, time.monotonic(), Twist())
                    for name, priority in [('controller', 10), ('recovery', 20), ('alignment', 30)]}
    node._owner = 'alignment'
    node._owner_time = time.monotonic()
    from types import SimpleNamespace
    node._owner_cb(SimpleNamespace(data='controller'))
    node._receive('alignment', Twist())
    assert node.sources['alignment']['stamp'] == float('-inf')
    node._receive('controller', Twist())
    assert node.sources['controller']['stamp'] > 0
    assert node._allowed_sources(time.monotonic()) == {'controller'}
    assert node._allowed_sources(time.monotonic() + 1) == set()


def test_direct_finalize_and_docking_have_separate_authorization():
    import time
    from types import SimpleNamespace
    node = object.__new__(VelocityCommandMux)
    node._owner_time = time.monotonic()
    node._owner = 'alignment'
    assert node._allowed_sources(time.monotonic()) == {'alignment'}
    node._owner = 'recovery'
    assert node._allowed_sources(time.monotonic()) == {'recovery'}
    node._owner = 'docking'
    node._docking_state_cb(SimpleNamespace(data='IDLE'))
    assert not node._allowed_sources(time.monotonic())
    for state in ('VISUAL_APPROACH', 'ODOM_APPROACH', 'BACK_IN_CONTACT'):
        node._docking_state_cb(SimpleNamespace(data=state))
        assert node._allowed_sources(time.monotonic()) == {'alignment'}
    node._docking_state_time -= 1
    assert not node._allowed_sources(time.monotonic())
