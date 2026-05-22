import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    driver_config = os.path.join(
        get_package_share_directory('slam_control'), 'params', 'lslidar_x10.yaml')

    lslidar_node = Node(
        package='lslidar_driver',
        executable='lslidar_driver_node',
        name='lslidar_driver_node',
        namespace='x10',
        parameters=[driver_config],
        remappings=[('/x10/scan', '/scan')],
        output='screen',
    )

    tf_base_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser',
        arguments=['0.29374', '-0.003', '0', '0', '0', '3.14159', 'base_link', 'laser_link'],
        output='screen',
    )

    tf_base_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_imu',
        arguments=['0.0', '0.0', '0', '0', '0', '0.0', 'base_link', 'gyro_link'],
        output='screen',
    )

    return LaunchDescription([
        tf_base_laser,
        lslidar_node,
        tf_base_imu,
    ])
