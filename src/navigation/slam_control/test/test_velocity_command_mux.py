import pytest
from geometry_msgs.msg import Twist

from slam_control.velocity_command_mux import (
    VelocityCommandMux,
    select_source,
    validate_unique_topics,
)


def _source(priority, stamp, message):
    return {'priority': priority, 'stamp': stamp, 'message': message}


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
    node._publisher = _RecordingPublisher()
    node.get_logger = lambda: _Logger()

    node._publish()
    node._publish()

    assert len(node._publisher.messages) == 1
    assert node._publisher.messages[0].linear.x == 0.0
    assert node._publisher.messages[0].angular.z == 0.0
