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
    foot_state_topic = LaunchConfiguration('foot_state_topic')
    cpu_affinity = LaunchConfiguration('cpu_affinity')

    slam_share = get_package_share_directory('slam_control')
    ekf_params = os.path.join(slam_share, 'params', 'ekf_odom.yaml')

    wheel_odom_node = Node(
        package='slam_control',
        executable='wheel_odom_from_foot',
        name='wheel_odom_from_foot',
        prefix=['taskset -c ', cpu_affinity],
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'foot_state_topic': foot_state_topic,
            'wheel_odom_topic': '/wheel_odom',
            'wheel_base_m': wheel_base_m,
        }],
    )

    imu_filter_node = Node(
        package='slam_control',
        executable='imu_gyro_bias_filter',
        name='imu_gyro_bias_filter',
        prefix=['taskset -c ', cpu_affinity],
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'input_topic': '/imu/data_raw',
            'output_topic': '/imu/data_nav',
            'wheel_odom_topic': '/wheel_odom',
        }],
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        prefix=['taskset -c ', cpu_affinity],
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
            'cpu_affinity',
            default_value='1',
            description='CPU affinity for wheel odometry, IMU filtering and EKF; CPU1-4 are high-performance cores on the robot.'),
        DeclareLaunchArgument(
            'wheel_base_m',
            default_value='0.298',
            description='Must match robot_control_node wheel_base_m (m).'),
        DeclareLaunchArgument(
            'foot_state_topic',
            default_value='/foot_state',
            description='FootSideState topic from robot_control_node.'),
        wheel_odom_node,
        imu_filter_node,
        ekf_node,
    ])
