import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cpu_affinity = LaunchConfiguration('cpu_affinity')
    driver_config = os.path.join(
        get_package_share_directory('slam_control'), 'params', 'lslidar_x10.yaml')

    lslidar_node = Node(
        package='lslidar_driver',
        executable='lslidar_driver_node',
        name='lslidar_driver_node',
        namespace='x10',
        prefix=['taskset -c ', cpu_affinity],
        ros_arguments=['--disable-external-lib-logs'],
        parameters=[driver_config],
        remappings=[('/x10/scan', '/scan')],
        output='screen',
    )

    tf_base_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser',
        # 雷达倒装：绕 X 轴精确翻转 180°，避免近似欧拉角令左侧扫描高度变负。
        arguments=['--x', '0.29374', '--y', '-0.003', '--z', '0',
                   '--qx', '1', '--qy', '0', '--qz', '0', '--qw', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'laser_link'],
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
        DeclareLaunchArgument(
            'serial_no',
            default_value='',
            description='Ignored legacy argument kept for start_robot_service.sh compatibility.',
        ),
        DeclareLaunchArgument(
            'cpu_affinity',
            default_value='2',
            description='CPU affinity for the lidar driver; CPU1-4 are high-performance cores on the robot.',
        ),
        tf_base_laser,
        lslidar_node,
        tf_base_imu,
    ])
