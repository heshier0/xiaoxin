"""
Intel RealSense D435i bringup by USB physical port (factory-fixed wiring).

Usage:
  # 上下两台（读 config/usb_ports.yaml）
  ros2 launch realsense_bringup d435i.launch.py

  # 仅上相机
  ros2 launch realsense_bringup d435i.launch.py camera:=upper

  # 仅下相机
  ros2 launch realsense_bringup d435i.launch.py camera:=lower

  # 临时覆盖某个 USB 口（标定用）
  ros2 launch realsense_bringup d435i.launch.py camera:=upper usb_port_id:=2-1.5
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _load_usb_ports_config():
    config_path = os.path.join(
        get_package_share_directory('realsense_bringup'),
        'config',
        'camera_config.yaml',
    )
    with open(config_path, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)['cameras']


def _bool_str(value):
    return 'true' if value else 'false'


def _realsense_include(camera_cfg, usb_port_override=None):
    rs_share = get_package_share_directory('realsense2_camera')
    rs_launch = os.path.join(rs_share, 'launch', 'rs_launch.py')

    usb_port_id = usb_port_override or camera_cfg['usb_port_id']
    rs = camera_cfg.get('realsense', {})

    launch_arguments = {
        'camera_name': camera_cfg['camera_name'],
        'camera_namespace': camera_cfg['camera_namespace'],
        'usb_port_id': usb_port_id,
        'depth_module.depth_profile': rs.get(
            'depth_module.depth_profile', '640x480x6'),
        'rgb_camera.color_profile': rs.get(
            'rgb_camera.color_profile', '640x480x6'),
        'align_depth.enable': _bool_str(rs.get('align_depth.enable', True)),
        'enable_gyro': _bool_str(rs.get('enable_gyro', False)),
        'enable_accel': _bool_str(rs.get('enable_accel', False)),
        'pointcloud.enable': _bool_str(rs.get('pointcloud.enable', False)),
    }

    if 'unite_imu_method' in rs:
        launch_arguments['unite_imu_method'] = str(rs['unite_imu_method'])
    if rs.get('enable_sync'):
        launch_arguments['enable_sync'] = 'true'
    if rs.get('global_time_enabled'):
        launch_arguments['global_time_enabled'] = 'true'

    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(rs_launch),
        launch_arguments=launch_arguments.items(),
    )


def _static_tf(camera_cfg):
    tf = camera_cfg['tf']
    x, y, z = tf['xyz']
    roll, pitch, yaw = tf['rpy']
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=f"base_to_{camera_cfg['camera_name']}",
        arguments=[
            str(x), str(y), str(z),
            str(roll), str(pitch), str(yaw),
            tf['parent'], tf['child'],
        ],
        output='screen',
    )


def _launch_setup(context, *args, **kwargs):
    camera_sel = LaunchConfiguration('camera').perform(context)
    usb_port_override = LaunchConfiguration('usb_port_id').perform(context).strip()

    cameras = _load_usb_ports_config()
    selected = []
    if camera_sel in ('all', 'dual', 'both'):
        selected = ['upper', 'lower']
    elif camera_sel in cameras:
        selected = [camera_sel]
    else:
        raise RuntimeError(
            f"Invalid camera='{camera_sel}', use upper | lower | all")

    actions = []
    for role in selected:
        cfg = cameras[role]
        override = usb_port_override if len(selected) == 1 else ''
        actions.append(_realsense_include(cfg, override or None))
        actions.append(_static_tf(cfg))
    return actions


def generate_launch_description():
    declare_camera = DeclareLaunchArgument(
        'camera',
        default_value='all',
        description='upper | lower | all (both cameras from usb_ports.yaml)',
    )
    declare_usb_port = DeclareLaunchArgument(
        'usb_port_id',
        default_value='',
        description='Override usb_port_id when camera is upper or lower only',
    )

    return LaunchDescription([
        declare_camera,
        declare_usb_port,
        OpaqueFunction(function=_launch_setup),
    ])
