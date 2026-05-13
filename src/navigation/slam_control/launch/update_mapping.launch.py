from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    cartographer_localization_arguments = [
        '-configuration_directory', FindPackageShare('slam_control').find('slam_control') + '/config',
        '-configuration_basename', 'm10p_2d_update.lua',
        '-saved_pose_filename='
    ]
    pbstream_filename = [LaunchConfiguration('map_filename'), '.pbstream'] 
    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=cartographer_localization_arguments + [
            '-load_state_filename', pbstream_filename,
        ],
        remappings=[('/imu', '/imu/data_raw')],
        output='screen',  # 加载地图时运行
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

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        cartographer_node,
        occupancy_grid_node,
    ])
