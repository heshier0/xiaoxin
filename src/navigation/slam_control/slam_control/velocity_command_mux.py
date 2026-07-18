#!/usr/bin/env python3

import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


def select_source(sources, now, timeout):
    fresh = [
        (state['priority'], name, state['message'])
        for name, state in sources.items()
        if now - state['stamp'] <= timeout
    ]
    if not fresh:
        return None, None
    _, name, message = max(fresh)
    return name, message


def validate_unique_topics(topics):
    if len(set(topics.values())) != len(topics):
        raise ValueError(
            'velocity command input and output topics must be unique: %s'
            % topics)


class VelocityCommandMux(Node):
    """Publish one stable velocity stream from mutually exclusive command inputs."""

    def __init__(self):
        super().__init__('velocity_command_mux')

        self.declare_parameter('controller_topic', '/cmd_vel_controller')
        self.declare_parameter('recovery_topic', '/cmd_vel_recovery')
        self.declare_parameter('alignment_topic', '/cmd_vel_alignment')
        self.declare_parameter('output_topic', '/cmd_vel_nav')
        self.declare_parameter('source_timeout', 0.5)
        self.declare_parameter('publish_rate', 20.0)

        self.source_timeout = max(
            0.05, float(self.get_parameter('source_timeout').value))
        publish_rate = max(
            1.0, float(self.get_parameter('publish_rate').value))
        self.sources = {
            'controller': {'priority': 10, 'stamp': float('-inf'), 'message': Twist()},
            'recovery': {'priority': 20, 'stamp': float('-inf'), 'message': Twist()},
            'alignment': {'priority': 30, 'stamp': float('-inf'), 'message': Twist()},
        }
        self._last_source = None

        controller_topic = self.get_parameter('controller_topic').value
        recovery_topic = self.get_parameter('recovery_topic').value
        alignment_topic = self.get_parameter('alignment_topic').value
        output_topic = self.get_parameter('output_topic').value

        resolved_topics = {
            name: self.resolve_topic_name(topic)
            for name, topic in {
                'controller': controller_topic,
                'recovery': recovery_topic,
                'alignment': alignment_topic,
                'output': output_topic,
            }.items()
        }
        validate_unique_topics(resolved_topics)

        self._publisher = self.create_publisher(Twist, output_topic, 10)
        self.create_subscription(
            Twist, controller_topic,
            lambda message: self._receive('controller', message), 10)
        self.create_subscription(
            Twist, recovery_topic,
            lambda message: self._receive('recovery', message), 10)
        self.create_subscription(
            Twist, alignment_topic,
            lambda message: self._receive('alignment', message), 10)
        self.create_timer(1.0 / publish_rate, self._publish)

        self.get_logger().info(
            'velocity_command_mux active: controller=%s recovery=%s alignment=%s output=%s'
            % (controller_topic, recovery_topic, alignment_topic, output_topic))

    def _receive(self, source, message):
        self.sources[source]['message'] = message
        self.sources[source]['stamp'] = time.monotonic()

    def _publish(self):
        source, message = select_source(
            self.sources, time.monotonic(), self.source_timeout)
        if message is None:
            if self._last_source is None:
                return
            message = Twist()
        self._publisher.publish(message)

        if source != self._last_source:
            self.get_logger().info('velocity command source: %s' % (source or 'idle'))
            self._last_source = source


def main(args=None):
    rclpy.init(args=args)
    node = VelocityCommandMux()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
