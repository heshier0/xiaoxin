import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node

from slam_control.site_paths import default_map_prefix


def generate_launch_description():
    slam_share = get_package_share_directory('slam_control')
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_filename = LaunchConfiguration('map_filename')
    launch_wheel_odometry_ekf = LaunchConfiguration('launch_wheel_odometry_ekf')
    wheel_base_m = LaunchConfiguration('wheel_base_m')
    foot_state_topic = LaunchConfiguration('foot_state_topic')
    wheel_ekf_cpu_affinity = LaunchConfiguration('wheel_ekf_cpu_affinity')

    amcl_params = os.path.join(slam_share, 'params', 'amcl_params.yaml')
    wheel_ekf_launch = os.path.join(
        slam_share, 'launch', 'wheel_odometry_ekf.launch.py')

    wheel_ekf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(wheel_ekf_launch),
        condition=IfCondition(launch_wheel_odometry_ekf),
        launch_arguments=[
            ('use_sim_time', use_sim_time),
            ('wheel_base_m', wheel_base_m),
            ('foot_state_topic', foot_state_topic),
            ('cpu_affinity', wheel_ekf_cpu_affinity),
        ],
    )

    map_server = LifecycleNode(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        namespace='',
        output='screen',
        parameters=[{
            'yaml_filename': map_filename,
            'use_sim_time': use_sim_time,
        }],
    )

    amcl = LifecycleNode(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        namespace='',
        output='screen',
        parameters=[amcl_params, {'use_sim_time': use_sim_time}],
        remappings=[('scan', '/scan')],
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        namespace='',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': ['map_server', 'amcl'],
            'bond_timeout': 4.0,
            'attempt_respawn_reconnection': True,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'map_filename',
            default_value=f'{default_map_prefix()}.yaml',
            description='Full occupancy-grid YAML path loaded by nav2_map_server.'),
        DeclareLaunchArgument(
            'launch_wheel_odometry_ekf', default_value='true',
            description='Set false if EKF odometry is already started by systemd.'),
        DeclareLaunchArgument('wheel_base_m', default_value='0.349'),
        DeclareLaunchArgument('foot_state_topic', default_value='/foot_state'),
        DeclareLaunchArgument('wheel_ekf_cpu_affinity', default_value='1'),
        wheel_ekf,
        map_server,
        amcl,
        lifecycle_manager,
    ])
