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
                       'waypoint_follower',
                       'collision_monitor',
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

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {
        'use_sim_time': use_sim_time,
        'autostart': autostart,
        'default_nav_to_pose_bt_xml': bt_nav_to_pose,
        'default_nav_through_poses_bt_xml': bt_nav_through,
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
        default_value='0-2',
        description=(
            'CPU affinity for the multithreaded Nav2 component container; '
            'kept separate from collision_monitor and Cartographer.'))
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
                package='nav2_waypoint_follower',
                plugin='nav2_waypoint_follower::WaypointFollower',
                name='waypoint_follower',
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
        parameters=[{
            'cmd_vel_topic': 'cmd_vel_pre_collision',
            'dock_speed': 0.04,
            # The robot has historically reached the contacts at ~0.85-0.90 m.
            # Keep a small margin, but do not allow a full 1.20 m wheel-spin
            # before deciding that this lane missed the charger.
            'dock_distance': 1.05,
            'dock_distance_min': 1.05,
            'dock_timeout': 45.0,
            'dock_timeout_margin': 10.0,
            'dock_yaw_hold_gain': 0.35,
            'dock_yaw_hold_max': 0.04,
            'dock_slow_after_m': 0.60,
            'dock_contact_speed': 0.025,
            # Abort quickly if fused odometry reports motion opposite to the
            # commanded reverse direction.  This is a safety guard, not an
            # automatic sign correction.
            'dock_direction_guard_enabled': True,
            'dock_direction_guard_grace_sec': 0.8,
            'dock_direction_wrong_way_distance_m': 0.03,
            'dock_direction_min_speed_mps': 0.015,
            'dock_direction_mismatch_cycles': 3,
            # No-vision charger: stop on asymmetric edge contact and search a
            # few bounded lateral lanes instead of continuing blind wheel-spin.
            'dock_edge_yaw_error_rad': 0.070,
            'dock_edge_yaw_hold_sec': 0.60,
            'dock_edge_min_reverse_m': 0.35,
            'dock_back_collision_settle_sec': 0.80,
            'dock_max_retries': 4,
            'dock_retry_clearance_m': 0.18,
            'dock_retry_forward_speed': 0.05,
            'dock_retry_lateral_step_m': 0.04,
            'dock_retry_max_lateral_offset_m': 0.08,
            'dock_retry_shift_speed': 0.04,
            'dock_retry_move_timeout_sec': 8.0,
            'dock_retry_yaw_tolerance_rad': 0.045,
            'dock_retry_yaw_speed_max': 0.16,
            'dock_total_timeout_sec': 150.0,
        }],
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
        parameters=[configured_params],
        output='screen',
    )

    rotation_safety_filter_node = Node(
        package='slam_control',
        executable='rotation_safety_filter',
        name='rotation_safety_filter',
        prefix=['taskset -c ', rotation_safety_cpu_affinity],
        parameters=[{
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

    ld.add_action(auto_docking_node)
    ld.add_action(velocity_command_mux_node)
    ld.add_action(simple_odom_node)
    ld.add_action(collision_monitor_node)
    ld.add_action(rotation_safety_filter_node)

    ld.add_action(load_nav2_container)
    ld.add_action(load_composable_nodes)

    return ld
