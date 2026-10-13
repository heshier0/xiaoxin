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
        ros_arguments=['--disable-external-lib-logs'],
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'foot_state_topic': foot_state_topic,
            'wheel_odom_topic': '/wheel_odom',
            'wheel_base_m': wheel_base_m,
            # Encoder magnitude is not fused here.  Its direction may repair
            # only a strict multi-sample global sign inversion in MCU feedback.
            'feedback_sign_repair_from_encoder': True,
            'feedback_sign_repair_max_abs_cmd_wz': 0.10,
            'direction_check_cmd_min_speed_mps': 0.02,
            'direction_check_measured_min_speed_mps': 0.015,
            'direction_mismatch_consecutive': 3,
        }],
    )

    imu_filter_node = Node(
        package='slam_control',
        executable='imu_gyro_bias_filter',
        name='imu_gyro_bias_filter',
        prefix=['taskset -c ', cpu_affinity],
        ros_arguments=['--disable-external-lib-logs'],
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
        ros_arguments=['--disable-external-lib-logs'],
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
            default_value='0.349',
            description='Must match robot_control_node wheel_base_m (m).'),
        DeclareLaunchArgument(
            'foot_state_topic',
            default_value='/foot_state',
            description='FootSideState topic from robot_control_node.'),
        wheel_odom_node,
        imu_filter_node,
        ekf_node,
    ])
