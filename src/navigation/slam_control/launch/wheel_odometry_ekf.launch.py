"""Wheel encoder odometry + robot_localization EKF -> /odom and odom->base_link TF."""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    wheel_base_m = LaunchConfiguration('wheel_base_m')
    wheel_diameter_m = LaunchConfiguration('wheel_diameter_m')
    gear_ratio = LaunchConfiguration('gear_ratio')
    foot_speed_linear_scale = LaunchConfiguration('foot_speed_linear_scale')
    foot_speed_angular_scale = LaunchConfiguration('foot_speed_angular_scale')
    foot_state_topic = LaunchConfiguration('foot_state_topic')
    wheel_odom_stamp_source = LaunchConfiguration('wheel_odom_stamp_source')

    slam_share = get_package_share_directory('slam_control')
    ekf_params = os.path.join(slam_share, 'params', 'ekf_odom.yaml')

    wheel_odom_node = Node(
        package='slam_control',
        executable='wheel_odom_from_foot',
        name='wheel_odom_from_foot',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'foot_state_topic': foot_state_topic,
            'wheel_odom_topic': '/wheel_odom',
            'linear_source': 'foot_speed',
            'wheel_base_m': wheel_base_m,
            'wheel_diameter_m': wheel_diameter_m,
            'gear_ratio': gear_ratio,
            'foot_speed_linear_scale': foot_speed_linear_scale,
            'foot_speed_angular_scale': foot_speed_angular_scale,
            'stamp_source': wheel_odom_stamp_source,
        }],
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            ekf_params,
            {'use_sim_time': use_sim_time},
        ],
        remappings=[
            ('odometry/filtered', '/odom'),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'wheel_base_m',
            default_value='0.298',
            description='Must match robot_control_node wheel_base_m (m).'),
        DeclareLaunchArgument(
            'wheel_diameter_m',
            default_value='0.245',
            description='Drive wheel diameter used to convert motor rpm feedback to wheel odom.'),
        DeclareLaunchArgument(
            'gear_ratio',
            default_value='50.0',
            description='Drive motor reduction ratio used to convert motor rpm feedback to wheel odom.'),
        DeclareLaunchArgument(
            'foot_speed_linear_scale',
            default_value='1.0',
            description='Scale feedback-derived linear velocity to match chassis motion.'),
        DeclareLaunchArgument(
            'foot_speed_angular_scale',
            default_value='1.0',
            description='Scale feedback-derived angular velocity for diagnostics; EKF uses IMU yaw rate.'),
        DeclareLaunchArgument(
            'foot_state_topic',
            default_value='/foot_state',
            description='FootSideState topic from robot_control_node.'),
        DeclareLaunchArgument(
            'wheel_odom_stamp_source',
            default_value='node_now',
            description='Use node_now for monotonic odom stamps; foot_state uses hardware stamps.'),
        wheel_odom_node,
        ekf_node,
    ])
