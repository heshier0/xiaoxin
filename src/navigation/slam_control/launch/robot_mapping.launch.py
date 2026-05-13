from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch_ros.substitutions import FindPackageShare
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition
import os

def generate_launch_description():
  
    # 静态TF: base_link -> laser
    tf_base_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser',
        arguments=['0.0', '0.0', '0', '0', '0', '0.0', 'base_link', 'scan_front_link'],
        output='screen',
    )

    # 静态TF: base_link -> imu
    tf_base_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_imu',
        arguments=['0.0', '0.0', '0', '0', '0', '0.0', 'base_link', 'imu'],
        output='screen',
    )

    # 静态TF: laser -> link_lidar
    tf_laser_linklidar = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_imu',
        arguments=['0.0', '0.0', '0', '0', '0', '0.0', 'laser', 'link_lidar'],
        output='screen',
    )
    
    # Cartographer节点 - 动态构建参数
    cartographer_arguments = [
        '-configuration_directory', FindPackageShare('slam_control').find('slam_control') + '/config',
        '-configuration_basename', 'robot_mapping.lua',
        '-saved_pose_filename='
    ]
    
    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        parameters=[{'use_sim_time': True}],
        arguments=cartographer_arguments,
        remappings=[('/imu', '/imu_data'),('/odom','/dingo_velocity_controller/odom'),('/scan','/laser_scan_front/scan')],
        output='screen',
    )
    
    # 地图发布节点
    occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='occupancy_grid_node',
        name='occupancy_grid_node',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'resolution': 0.05,
            'publish_period_sec': 1.0
        }],
    )

    rviz_node = Node(
        package = 'rviz2',
        executable = 'rviz2',
        # on_exit = Shutdown(),
        parameters = [{'use_sim_time': True}],
    )

    
    return LaunchDescription([
        tf_laser_linklidar,
        tf_base_laser,
        tf_base_imu,
        occupancy_grid_node,
        cartographer_node,  
        rviz_node,
    ])