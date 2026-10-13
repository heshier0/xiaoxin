import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch.substitutions import LaunchConfiguration
from lifecycle_msgs.msg import Transition

from slam_control.site_paths import default_cartographer_map_prefix


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    cpu_affinity = LaunchConfiguration('cpu_affinity', default='4,6')
    wheel_ekf_cpu_affinity = LaunchConfiguration('wheel_ekf_cpu_affinity', default='1')
    wheel_base_m = LaunchConfiguration('wheel_base_m', default='0.349')
    foot_state_topic = LaunchConfiguration('foot_state_topic', default='/foot_state')
    launch_wheel_odometry_ekf = LaunchConfiguration(
        'launch_wheel_odometry_ekf', default='true')
    configuration_basename = LaunchConfiguration(
        'configuration_basename', default='m10p_2d_localization.lua')
    launch_drift_monitor = LaunchConfiguration(
        'launch_drift_monitor', default='true')
    drift_monitor_cpu_affinity = LaunchConfiguration(
        'drift_monitor_cpu_affinity', default='7')

    slam_share = get_package_share_directory('slam_control')
    wheel_ekf_launch = os.path.join(slam_share, 'launch', 'wheel_odometry_ekf.launch.py')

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

    cartographer_localization_arguments = [
        '-configuration_directory', os.path.join(slam_share, 'config'),
        '-configuration_basename', configuration_basename,
        '-saved_pose_filename='
    ]
    pbstream_filename = [LaunchConfiguration('map_filename'), '.pbstream']
    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        prefix=['taskset -c ', cpu_affinity],
        ros_arguments=['--disable-external-lib-logs'],
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=cartographer_localization_arguments + [
            '-load_state_filename', pbstream_filename
        ],
        remappings=[('/imu', '/imu/data_nav')],
        output='screen',
    )

    drift_monitor = Node(
        package='slam_control',
        executable='localization_drift_monitor',
        name='localization_drift_monitor',
        condition=IfCondition(launch_drift_monitor),
        prefix=['taskset -c ', drift_monitor_cpu_affinity],
        ros_arguments=['--disable-external-lib-logs'],
        parameters=[{
            'use_sim_time': use_sim_time,
            'diagnostic_period_sec': 1.0,
            'window_sec': 5.0,
            'global_correction_warn_m': 0.10,
            'global_correction_critical_m': 0.20,
            'local_vs_odom_warn_m': 0.10,
            'local_vs_odom_warn_ratio': 0.08,
            'wheel_vs_odom_warn_ratio': 0.06,
            'scale_history_size': 30,
            'scale_min_samples': 6,
            'scale_stddev_max': 0.025,
        }],
        output='screen',
    )

    yaml_filename = [LaunchConfiguration('map_filename'), '.yaml']
    map_server = LifecycleNode(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        namespace='',
        output='screen',
        parameters=[{
            'yaml_filename': yaml_filename,
            'use_sim_time': use_sim_time
        }])

    configure_map_server = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(map_server),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )

    activate_map_server = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=map_server,
            goal_state='inactive',
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(map_server),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                )
            ],
        )
    )

    delayed_map_server_configure = RegisterEventHandler(
        OnProcessStart(
            target_action=map_server,
            on_start=[
                TimerAction(
                    period=2.0,
                    actions=[configure_map_server],
                )
            ],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'map_filename',
            default_value=default_cartographer_map_prefix(),
            description='No extension; uses ROBOT_MAP_DIR + ROBOT_DEFAULT_MAP_STEM if unset env.',
        ),
        DeclareLaunchArgument(
            'cpu_affinity',
            default_value='4,6',
            description=(
                'CPU affinity for Cartographer; defaults to primary '
                'high-performance CPU 4 plus lightly loaded CPU 6 so '
                'constraint building does not delay TF publication.'),
        ),
        DeclareLaunchArgument(
            'wheel_ekf_cpu_affinity',
            default_value='1',
            description='CPU affinity passed to wheel_odometry_ekf.launch.py.'),
        DeclareLaunchArgument(
            'wheel_base_m',
            default_value='0.349',
            description='Must match robot_control_node wheel_base_m (m).'),
        DeclareLaunchArgument(
            'foot_state_topic',
            default_value='/foot_state',
            description='FootSideState topic from robot_control_node.'),
        DeclareLaunchArgument(
            'launch_wheel_odometry_ekf',
            default_value='true',
            description='Set false when wheel_odometry_ekf is already running (e.g. start_robot_service / xiaoxin.service).'),
        DeclareLaunchArgument(
            'launch_drift_monitor',
            default_value='true',
            description='Publish/log local-SLAM vs EKF/wheel drift diagnostics.'),
        DeclareLaunchArgument(
            'drift_monitor_cpu_affinity',
            default_value='7',
            description='CPU affinity for low-rate localization drift diagnostics.'),
        DeclareLaunchArgument(
            'configuration_basename',
            default_value='m10p_2d_localization.lua',
            description='Cartographer localization lua config basename. Use m10p_2d_localization_global.lua for boot global localization.'),
        wheel_ekf,
        cartographer_node,
        drift_monitor,
        map_server,
        delayed_map_server_configure,
        activate_map_server,
    ])
