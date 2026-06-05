import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch import LaunchDescription
from launch_ros.actions import Node

_LASER_OFFSET_X = os.environ.get('ROBOT_LASER_OFFSET_X', '0.3862')
_LASER_OFFSET_Y = os.environ.get('ROBOT_LASER_OFFSET_Y', '0.0')
_LASER_OFFSET_Z = os.environ.get('ROBOT_LASER_OFFSET_Z', '0.149')
_LASER_MOUNT_YAW = os.environ.get('ROBOT_LASER_MOUNT_YAW', '0.0')


def generate_launch_description():
    sick_hostname = LaunchConfiguration('sick_hostname')
    laser_offset_x = LaunchConfiguration('laser_offset_x')
    laser_offset_y = LaunchConfiguration('laser_offset_y')
    laser_offset_z = LaunchConfiguration('laser_offset_z')
    laser_mount_yaw = LaunchConfiguration('laser_mount_yaw')
    sick_launch_file = os.path.join(
        get_package_share_directory('sick_scan_xd'), 'launch', 'sick_tim_5xx_ASCII.launch')

    sick_lidar_node = Node(
        package='sick_scan_xd',
        executable='sick_generic_caller',
        name='sick_scan',
        arguments=[
            sick_launch_file,
            ['hostname:=', sick_hostname],
            'port:=2111',
            'frame_id:=laser_link',
            'laserscan_topic:=scan',
            'cloud_topic:=cloud',
            'tf_publish_rate:=0.0',
            'range_min:=0.05',
        ],
        output='screen',
    )

    tf_base_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser',
        arguments=[
            laser_offset_x, laser_offset_y, laser_offset_z, '0', '0',
            laser_mount_yaw,
            'base_link', 'laser_link',
        ],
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
            'sick_hostname',
            default_value='192.168.10.222',
            description='SICK TiM571 lidar IP address',
        ),
        DeclareLaunchArgument(
            'laser_offset_x',
            default_value=_LASER_OFFSET_X,
            description='Forward offset (m) from base_link to laser_link.',
        ),
        DeclareLaunchArgument(
            'laser_offset_y',
            default_value=_LASER_OFFSET_Y,
            description='Lateral offset (m) from base_link to laser_link.',
        ),
        DeclareLaunchArgument(
            'laser_offset_z',
            default_value=_LASER_OFFSET_Z,
            description='Vertical offset (m) from base_link to laser_link.',
        ),
        DeclareLaunchArgument(
            'laser_mount_yaw',
            default_value=_LASER_MOUNT_YAW,
            description='Static yaw (rad) from base_link to laser_link.',
        ),
        DeclareLaunchArgument(
            'serial_no',
            default_value='',
            description='Ignored legacy argument kept for start_robot_service.sh compatibility.',
        ),
        tf_base_laser,
        sick_lidar_node,
        tf_base_imu,
    ])
