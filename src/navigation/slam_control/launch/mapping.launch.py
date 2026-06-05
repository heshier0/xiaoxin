import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    slam_share = get_package_share_directory('slam_control')
    record_arg = DeclareLaunchArgument(
        'record',
        default_value='false',
        description='Whether to record the rosbag'
    )
    carto_config_arg = DeclareLaunchArgument(
        'cartographer_config',
        default_value='m10p_2d_imu.lua',
        description='Mapping uses standalone m10p_2d_imu.lua (Cartographer publishes map->base_link). '
                    'Use m10p_2d_imu_external_odom.lua only if wheel EKF must fuse during mapping.',
    )

    # # 雷达驱动节点
    # driver_config = os.path.join(get_package_share_directory('slam_control'),'params','lslidar_x10.yaml')
    # lslidar_node = Node(
    #     package='lslidar_driver',
    #     executable='lslidar_driver_node',
    #     name='lslidar_driver_node',
    #     namespace='x10', # 与对应yaml文件中命名空间一致
    #     parameters=[driver_config],
    #     remappings=[('/x10/scan', '/scan')], # 重映射话题
    #     output='screen'
    # )
    
    # # 静态TF: base_link -> laser_link
    # tf_base_laser = Node(
    #     package='tf2_ros',
    #     executable='static_transform_publisher',
    #     name='base_to_laser',
    #     arguments=['0.294', '0.0', '0', '0', '0', '3.14159', 'base_link', 'laser_link'],
    #     output='screen'
    # )
    
    # Cartographer节点 - 动态构建参数（默认与 start_robot_service 中 EKF 里程一致）
    cartographer_arguments = [
        '-configuration_directory', os.path.join(slam_share, 'config'),
        '-configuration_basename', LaunchConfiguration('cartographer_config'),
        '-saved_pose_filename='
    ]
    
    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=cartographer_arguments,
        remappings=[('/imu', '/imu/data_raw')],
        output='screen',
    )
    
    # 地图发布节点
    occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='occupancy_grid_node',
        name='occupancy_grid_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'resolution': 0.05,
            'publish_period_sec': 5.0
        }],
    )

    # 只记录必要话题：
    rosbag_record_simple = ExecuteProcess(
        condition=IfCondition(LaunchConfiguration('record')),
        cmd=[
            'ros2', 'bag', 'record',
            '/scan',                    # 必须记录的话题
            '/imu/data_raw',
        ],
        output='screen'
    )
    
    return LaunchDescription([
        record_arg,
        carto_config_arg,
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        # lslidar_node,
        # tf_base_laser,
        occupancy_grid_node,
        cartographer_node,  # 建图模式
        rosbag_record_simple,
    ])
