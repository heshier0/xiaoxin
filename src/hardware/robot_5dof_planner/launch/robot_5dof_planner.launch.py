import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder


def _include(package_name: str, relative_path: str, condition=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory(package_name), relative_path)
        ),
        condition=condition,
    )


def generate_launch_description():
    moveit_config_pkg_name = "robot_5dof_moveit_config"
    robot_name = "robot_5dof"
    moveit_config = MoveItConfigsBuilder(
        robot_name, package_name=moveit_config_pkg_name
    ).to_moveit_configs()

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='false',
        description='Whether to start RViz',
    )
    start_robot_control_arg = DeclareLaunchArgument(
        'start_robot_control',
        default_value='false',
        description='Whether to start the hardware bridge node',
    )
    local_ip_arg = DeclareLaunchArgument('local_ip', default_value='192.168.0.201')
    local_port_arg = DeclareLaunchArgument('local_port', default_value='20000')
    remote_ip_arg = DeclareLaunchArgument('remote_ip', default_value='192.168.0.200')
    remote_port_arg = DeclareLaunchArgument('remote_port', default_value='1234')
    shutdown_log_path_arg = DeclareLaunchArgument(
        'shutdown_log_path', default_value='/home/user/robot_log/shutdown_info.log'
    )
    foot_update_rate_hz_arg = DeclareLaunchArgument("foot_update_rate_hz", default_value="20.0")
    max_v_arg = DeclareLaunchArgument("max_v", default_value="0.3")
    max_a_arg = DeclareLaunchArgument("max_a", default_value="0.3")
    max_decel_arg = DeclareLaunchArgument("max_decel", default_value="0.6")

    max_w_arg = DeclareLaunchArgument("max_w", default_value="0.3")
    max_alpha_arg = DeclareLaunchArgument("max_alpha", default_value="0.3")
    max_alpha_decel_arg = DeclareLaunchArgument("max_alpha_decel", default_value="0.6")
    encoder_counts_per_motor_rev_arg = DeclareLaunchArgument(
        "encoder_counts_per_motor_rev",
        default_value="65536.0",
        description=(
            "MCU encoder position counts per motor revolution. Keep 65536 "
            "until calibrated from a measured wheel revolution."),
    )
    log_level_arg = DeclareLaunchArgument(
        'log_level',
        default_value='info',
        description='Logging level (debug, info, warn, error, fatal)',
    )

    rsp_launch = _include(moveit_config_pkg_name, 'launch/rsp.launch.py')
    static_tf_launch = _include(moveit_config_pkg_name, 'launch/static_virtual_joint_tfs.launch.py')
    move_group_launch = _include(moveit_config_pkg_name, 'launch/move_group.launch.py')
    rviz_launch = _include(
        moveit_config_pkg_name,
        'launch/moveit_rviz.launch.py',
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    robot_controller_node = Node(
        package='robot_control_node',
        executable='robot_controller',
        name='robot_controller',
        output='screen',
        condition=IfCondition(LaunchConfiguration('start_robot_control')),
        parameters=[
            {
                'local_ip': LaunchConfiguration('local_ip'),
                'local_port': LaunchConfiguration('local_port'),
                'remote_ip': LaunchConfiguration('remote_ip'),
                'remote_port': LaunchConfiguration('remote_port'),
                'shutdown_log_path': LaunchConfiguration('shutdown_log_path'),
                "foot_update_rate_hz": LaunchConfiguration("foot_update_rate_hz"),
                "max_v": LaunchConfiguration("max_v"),
                "max_a": LaunchConfiguration("max_a"),
                "max_decel": LaunchConfiguration("max_decel"),
                "max_w": LaunchConfiguration("max_w"),
                "max_alpha": LaunchConfiguration("max_alpha"),
                "max_alpha_decel": LaunchConfiguration("max_alpha_decel"),
                "encoder_counts_per_motor_rev": LaunchConfiguration(
                    "encoder_counts_per_motor_rev"),
            }
        ],
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
    )

    planner_node = Node(
        package='robot_5dof_planner',
        executable='robot_5dof_planner_node',
        name='robot_5dof_planner_node',
        output='screen',
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
        ],
        arguments=['--ros-args', '--log-level', LaunchConfiguration('log_level')],
    )

    return LaunchDescription(
        [
            use_rviz_arg,
            start_robot_control_arg,
            local_ip_arg,
            local_port_arg,
            remote_ip_arg,
            remote_port_arg,
            shutdown_log_path_arg,
            foot_update_rate_hz_arg,
            max_v_arg,
            max_a_arg,
            max_decel_arg,
            max_w_arg,
            max_alpha_arg,
            max_alpha_decel_arg,
            encoder_counts_per_motor_rev_arg,
            log_level_arg,
            rsp_launch,
            static_tf_launch,
            move_group_launch,
            rviz_launch,
            robot_controller_node,
            planner_node,
        ]
    )
