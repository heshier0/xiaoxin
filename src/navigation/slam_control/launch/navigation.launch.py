# Copyright (c) 2018 Intel Corporation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode, ParameterFile
from launch_ros.substitutions import FindPackageShare

from nav2_common.launch import RewrittenYaml


def _env_flag(name, default='false'):
    return os.environ.get(name, default).strip().lower() in {
        '1', 'true', 'yes', 'on'}


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory('slam_control')
    use_depth_obstacles = _env_flag('ROBOT_USE_DEPTH_OBSTACLES', 'false')
    require_depth_obstacles = _env_flag(
        'ROBOT_REQUIRE_DEPTH_OBSTACLES', 'false')
    if require_depth_obstacles and not use_depth_obstacles:
        raise RuntimeError(
            'ROBOT_REQUIRE_DEPTH_OBSTACLES=true requires ROBOT_USE_DEPTH_OBSTACLES=true')
    default_params_name = (
        'nav2_params_depth_obstacles.yaml'
        if use_depth_obstacles else 'nav2_params_origin.yaml'
    )
    alignment_cmd_topic = os.environ.get(
        'ROBOT_DIRECT_CMD_TOPIC', '/cmd_vel_alignment')
    if alignment_cmd_topic in {'cmd_vel_nav', '/cmd_vel_nav'}:
        alignment_cmd_topic = '/cmd_vel_alignment'

    namespace = LaunchConfiguration('namespace')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    params_file = LaunchConfiguration('params_file')
    use_composition = LaunchConfiguration('use_composition')
    use_respawn = LaunchConfiguration('use_respawn')
    log_level = LaunchConfiguration('log_level')
    sim = LaunchConfiguration('sim')
    nav2_cpu_affinity = LaunchConfiguration('nav2_cpu_affinity')
    collision_monitor_cpu_affinity = LaunchConfiguration(
        'collision_monitor_cpu_affinity')
    rotation_safety_cpu_affinity = LaunchConfiguration(
        'rotation_safety_cpu_affinity')
    auto_docking_cpu_affinity = LaunchConfiguration(
        'auto_docking_cpu_affinity')

    lifecycle_nodes = ['controller_server',
                    #    'map_server',
                       'smoother_server',
                       'planner_server',
                       'behavior_server',
                       'bt_navigator',
                       'velocity_smoother']

    # Map fully qualified names to relative ones so the node's namespace can be prepended.
    # In case of the transforms (tf), currently, there doesn't seem to be a better alternative
    # https://github.com/ros/geometry2/issues/32
    # https://github.com/ros/robot_state_publisher/pull/30
    # TODO(orduno) Substitute with `PushNodeRemapping`
    #              https://github.com/ros2/launch_ros/issues/56
    remappings = [('/tf', 'tf'),
                  ('/tf_static', 'tf_static')]

    bt_nav_to_pose = os.path.join(bringup_dir, 'behavior_trees', 'nav_v2_replan_wait.xml')
    bt_nav_through = os.path.join(bringup_dir, 'behavior_trees', 'nav_v2_through_replan_wait.xml')
    docking_params = os.path.join(bringup_dir, 'config', 'docking.yaml')

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {
        'use_sim_time': use_sim_time,
        'autostart': autostart,
        'default_nav_to_pose_bt_xml': bt_nav_to_pose,
        'default_nav_through_poses_bt_xml': bt_nav_through,
        'movement_time_allowance': str(max(
            5.0, float(os.environ.get('ROBOT_NAV_DIAGNOSTIC_STALL_SEC', '40')))),
    }

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True),
        allow_substs=True)

    stdout_linebuf_envvar = SetEnvironmentVariable(
        'RCUTILS_LOGGING_BUFFERED_STREAM', '1')

    declare_namespace_cmd = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Top-level namespace')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true')
    
    declare_sim_cmd = DeclareLaunchArgument(
        'sim',
        default_value='false',
        description='Use simulation (Gazebo) clock if true')

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(bringup_dir, 'params', default_params_name),
        description='Full path to the ROS2 parameters file to use for all launched nodes')

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart', default_value='true',
        description='Automatically startup the nav2 stack')

    declare_use_composition_cmd = DeclareLaunchArgument(
        'use_composition', default_value='True',
        description='Use composed bringup if True')

    declare_use_respawn_cmd = DeclareLaunchArgument(
        'use_respawn', default_value='False',
        description='Whether to respawn if a node crashes. Applied when composition is disabled.')

    declare_log_level_cmd = DeclareLaunchArgument(
        'log_level', default_value='info',
        description='log level')
    declare_nav2_cpu_affinity_cmd = DeclareLaunchArgument(
        'nav2_cpu_affinity',
        default_value='0,2,7',
        description=(
            'CPU affinity for Nav2; keep CPU1 free for odometry/IMU/EKF, '
            'CPU3 for collision monitoring and CPU4,6 for localization.'))
    declare_collision_monitor_cpu_affinity_cmd = DeclareLaunchArgument(
        'collision_monitor_cpu_affinity',
        default_value='3',
        description='CPU affinity for collision_monitor.')
    declare_rotation_safety_cpu_affinity_cmd = DeclareLaunchArgument(
        'rotation_safety_cpu_affinity',
        default_value='5',
        description=(
            'CPU affinity for rotation_safety_filter; avoids '
            'Cartographer CPU 4.'))
    declare_auto_docking_cpu_affinity_cmd = DeclareLaunchArgument(
        'auto_docking_cpu_affinity',
        default_value='5',
        description='CPU affinity for the mostly idle auto_docking_node.')

    # sim 模式下启动一个假的里程计节点
    simple_odom_node = Node(
        package='slam_control',
        executable='fake_localizition_node',
        name='fake_localizition_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('sim'))
    )

    load_nav2_container = Node(
        condition=IfCondition(use_composition),
        name='nav2_container',
        package='rclcpp_components',
        executable='component_container_isolated',
        prefix=['taskset -c ', nav2_cpu_affinity],
        ros_arguments=['--disable-external-lib-logs'],
        parameters=[configured_params, {'autostart': autostart}],
        arguments=['--ros-args', '--log-level', log_level],
        remappings=remappings,
        output='screen')

    load_composable_nodes = LoadComposableNodes(
        condition=IfCondition(use_composition),
        target_container='nav2_container',
        composable_node_descriptions=[
            ComposableNode(
                package='nav2_controller',
                plugin='nav2_controller::ControllerServer',
                name='controller_server',
                parameters=[configured_params],
                remappings=remappings + [('cmd_vel', '/cmd_vel_controller')]),
            ComposableNode(
                package='nav2_smoother',
                plugin='nav2_smoother::SmootherServer',
                name='smoother_server',
                parameters=[configured_params],
                remappings=remappings),
            # ComposableNode(
            #     package='nav2_map_server',
            #     plugin='nav2_map_server::MapServer',
            #     name='map_server',
            #     parameters=[{
            #         'yaml_filename': yaml_filename  # 替换为你的地图路径
            #     }],
            #     remappings=remappings),
            ComposableNode(
                package='nav2_planner',
                plugin='nav2_planner::PlannerServer',
                name='planner_server',
                parameters=[configured_params],
                remappings=remappings),
            ComposableNode(
                package='nav2_behaviors',
                plugin='behavior_server::BehaviorServer',
                name='behavior_server',
                parameters=[configured_params],
                remappings=remappings + [('cmd_vel', '/cmd_vel_recovery')]),
            ComposableNode(
                package='nav2_bt_navigator',
                plugin='nav2_bt_navigator::BtNavigator',
                name='bt_navigator',
                parameters=[configured_params],
                remappings=remappings),
            ComposableNode(
                package='nav2_velocity_smoother',
                plugin='nav2_velocity_smoother::VelocitySmoother',
                name='velocity_smoother',
                parameters=[configured_params],
                remappings=remappings + [
                    ('cmd_vel', '/cmd_vel_nav'),
                    ('cmd_vel_smoothed', 'cmd_vel_pre_collision'),
                ]),
            ComposableNode(
                package='nav2_lifecycle_manager',
                plugin='nav2_lifecycle_manager::LifecycleManager',
                name='lifecycle_manager_navigation',
                parameters=[{'use_sim_time': use_sim_time,
                             'autostart': autostart,
                             'node_names': lifecycle_nodes}]),
        ],
    )

    auto_docking_node = Node(
        package='slam_control',
        executable='auto_docking_node',
        name='auto_docking_node',
        prefix=['taskset -c ', auto_docking_cpu_affinity],
        ros_arguments=['--disable-external-lib-logs'],
        parameters=[docking_params, {
            'cmd_vel_topic': alignment_cmd_topic,
        }],
        output='screen',
    )

    aruco_detector_node = Node(
        package='slam_control',
        executable='aruco_detector',
        name='aruco_detector',
        prefix=['taskset -c ', auto_docking_cpu_affinity],
        ros_arguments=['--disable-external-lib-logs'],
        parameters=[docking_params],
        output='screen',
    )

    velocity_command_mux_node = Node(
        package='slam_control',
        executable='velocity_command_mux',
        name='velocity_command_mux',
        parameters=[{
            'controller_topic': '/cmd_vel_controller',
            'recovery_topic': '/cmd_vel_recovery',
            'alignment_topic': alignment_cmd_topic,
            'output_topic': '/cmd_vel_nav',
            'source_timeout': 0.5,
            'publish_rate': 20.0,
        }],
        output='screen',
    )

    collision_monitor_node = Node(
        package='nav2_collision_monitor',
        executable='collision_monitor',
        name='collision_monitor',
        prefix=['taskset -c ', collision_monitor_cpu_affinity],
        ros_arguments=['--disable-external-lib-logs'],
        parameters=[configured_params],
        output='screen',
    )

    safety_lifecycle_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_safety',
        parameters=[{'use_sim_time': use_sim_time, 'autostart': autostart,
                     'node_names': ['collision_monitor'], 'bond_timeout': 4.0}],
        output='screen',
    )

    rotation_safety_filter_node = Node(
        package='slam_control',
        executable='rotation_safety_filter',
        name='rotation_safety_filter',
        prefix=['taskset -c ', rotation_safety_cpu_affinity],
        ros_arguments=['--disable-external-lib-logs'],
        parameters=[configured_params, {
            'raw_cmd_topic': 'cmd_vel_pre_collision',
            'collision_cmd_topic': 'cmd_vel_collision',
            'output_cmd_topic': 'cmd_vel',
            'scan_topic': '/scan',
            'laser_offset_x': 0.29374,
            'laser_offset_y': -0.003,
            'laser_yaw': 0.0,
            'laser_flip_y': True,
        }],
        output='screen',
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)
    ld.add_action(declare_nav2_cpu_affinity_cmd)
    ld.add_action(declare_collision_monitor_cpu_affinity_cmd)
    ld.add_action(declare_rotation_safety_cpu_affinity_cmd)
    ld.add_action(declare_auto_docking_cpu_affinity_cmd)
    ld.add_action(declare_sim_cmd)

    ld.add_action(DeclareLaunchArgument('launch_core', default_value='true'))
    ld.add_action(DeclareLaunchArgument('launch_peripherals', default_value='true'))
    # 重启导航核心期间保持速度仲裁和最终安全出口在线。
    ld.add_action(GroupAction(
        condition=IfCondition(LaunchConfiguration('launch_peripherals')), scoped=False,
        actions=[auto_docking_node, aruco_detector_node, velocity_command_mux_node,
                 simple_odom_node, rotation_safety_filter_node]))
    ld.add_action(GroupAction(
        condition=IfCondition(LaunchConfiguration('launch_core')), scoped=False,
        actions=[collision_monitor_node, safety_lifecycle_node,
                 load_nav2_container, load_composable_nodes]))

    return ld
