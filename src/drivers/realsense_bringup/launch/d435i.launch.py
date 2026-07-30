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
import re
import subprocess

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


_USB_PORT_RE = re.compile(r'\b\d+-\d+(?:\.\d+)+(?:-\d+)?\b')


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


def _normalize_usb_port_id(value):
    value = str(value).strip().strip("'\"")
    value = value.split(':', 1)[0]

    matches = _USB_PORT_RE.findall(value)
    if matches:
        value = matches[-1]

    return re.sub(r'(\.\d+)-\d+$', r'\1', value)


def _parse_rs_enumerate_devices(output):
    devices = {}
    current = {}

    def flush_current():
        serial = current.get('serial')
        port = current.get('usb_port_id') or current.get('physical_port')
        if serial and port:
            devices[_normalize_usb_port_id(port)] = serial

    for raw_line in output.splitlines():
        line = raw_line.strip()
        if not line:
            continue
        if line.startswith('Device info'):
            flush_current()
            current = {}
            continue
        if ':' not in line:
            continue

        key, value = [part.strip() for part in line.split(':', 1)]
        key = key.lower()
        if key == 'serial number':
            current['serial'] = value
        elif key in ('usb port id', 'usb port'):
            current['usb_port_id'] = value
        elif key == 'physical port':
            current['physical_port'] = value

    flush_current()
    return devices


def _scan_realsense_devices():
    try:
        result = subprocess.run(
            ['rs-enumerate-devices'],
            check=True,
            capture_output=True,
            text=True,
            timeout=8,
        )
    except FileNotFoundError as exc:
        raise RuntimeError(
            "rs-enumerate-devices was not found; install librealsense tools "
            "or source the RealSense environment before launching D435i cameras."
        ) from exc
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError(
            "rs-enumerate-devices timed out while scanning RealSense cameras."
        ) from exc
    except subprocess.CalledProcessError as exc:
        details = (exc.stderr or exc.stdout or '').strip()
        raise RuntimeError(
            f"rs-enumerate-devices failed while scanning RealSense cameras: {details}"
        ) from exc

    return _parse_rs_enumerate_devices(result.stdout)


def _resolve_camera_serials(cameras, port_to_serial, allow_missing=False):
    serials = {}
    connected_ports = ', '.join(sorted(port_to_serial)) or '<none>'

    for role, cfg in cameras.items():
        usb_port_id = _normalize_usb_port_id(cfg['usb_port_id'])
        serial_no = port_to_serial.get(usb_port_id)
        if not serial_no:
            if allow_missing:
                continue
            raise RuntimeError(
                f"{role} expected USB port {usb_port_id}, but connected "
                f"RealSense USB ports are: {connected_ports}"
            )
        if serial_no in serials.values():
            raise RuntimeError(
                f"{role} USB port {usb_port_id} resolved to duplicate "
                f"RealSense serial number {serial_no}"
            )
        serials[role] = serial_no

    return serials


def _realsense_include(camera_cfg, usb_port_override=None, serial_no=None):
    rs_share = get_package_share_directory('realsense2_camera')
    rs_launch = os.path.join(rs_share, 'launch', 'rs_launch.py')

    usb_port_id = usb_port_override or camera_cfg['usb_port_id']
    rs = camera_cfg.get('realsense', {})

    launch_arguments = {
        'camera_name': camera_cfg['camera_name'],
        'camera_namespace': camera_cfg['camera_namespace'],
        'usb_port_id': usb_port_id,
        'wait_for_device_timeout': str(
            rs.get('wait_for_device_timeout', -1.0)),
        'reconnect_timeout': str(rs.get('reconnect_timeout', 6.0)),
        'depth_module.depth_profile': rs.get(
            'depth_module.depth_profile', '640x480x6'),
        'rgb_camera.color_profile': rs.get(
            'rgb_camera.color_profile', '640x480x6'),
        'align_depth.enable': _bool_str(rs.get('align_depth.enable', True)),
        'enable_gyro': _bool_str(rs.get('enable_gyro', False)),
        'enable_accel': _bool_str(rs.get('enable_accel', False)),
        'pointcloud.enable': _bool_str(rs.get('pointcloud.enable', False)),
    }

    for key in (
        'enable_depth',
        'enable_color',
        'enable_infra1',
        'enable_infra2',
        'pointcloud.ordered_pc',
        'pointcloud.allow_no_texture_points',
    ):
        if key in rs:
            launch_arguments[key] = _bool_str(rs[key])

    if rs.get('config_file'):
        config_file = rs['config_file']
        if not os.path.isabs(config_file):
            config_file = os.path.join(
                get_package_share_directory('realsense_bringup'),
                'config',
                config_file,
            )
        launch_arguments['config_file'] = config_file

    if serial_no:
        launch_arguments['serial_no'] = f"_{serial_no}"
    if 'unite_imu_method' in rs:
        launch_arguments['unite_imu_method'] = str(rs['unite_imu_method'])
    if rs.get('enable_sync'):
        launch_arguments['enable_sync'] = 'true'
    if rs.get('global_time_enabled'):
        launch_arguments['global_time_enabled'] = 'true'
    if 'rotation_filter.enable' in rs:
        launch_arguments['rotation_filter.enable'] = _bool_str(
            rs['rotation_filter.enable'])
    if 'rotation_filter.rotation' in rs:
        launch_arguments['rotation_filter.rotation'] = str(
            rs['rotation_filter.rotation'])

    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(rs_launch),
        launch_arguments=launch_arguments.items(),
    )


def _depth_obstacle_filter_parameters(camera_cfg):
    params = dict(camera_cfg['depth_obstacle_filter'])
    params.pop('enabled', None)
    realsense = camera_cfg.get('realsense', {})
    rotation = (
        float(realsense.get('rotation_filter.rotation', 0.0))
        if realsense.get('rotation_filter.enable', False)
        else 0.0
    )
    params.setdefault('source_rotation_correction_degrees', -rotation)
    return params


def _depth_obstacle_filter(camera_cfg):
    return Node(
        package='realsense_bringup',
        executable='depth_obstacle_filter',
        name='depth_obstacle_filter',
        output='screen',
        parameters=[_depth_obstacle_filter_parameters(camera_cfg)],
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
    camera_start_delay = float(
        LaunchConfiguration('camera_start_delay').perform(context))

    cameras = _load_usb_ports_config()
    selected = []
    if camera_sel in ('all', 'dual', 'both'):
        selected = ['upper', 'lower']
    elif camera_sel in cameras:
        selected = [camera_sel]
    else:
        raise RuntimeError(
            f"Invalid camera='{camera_sel}', use upper | lower | all")

    selected_cameras = {}
    for role in selected:
        cfg = dict(cameras[role])
        if usb_port_override and len(selected) == 1:
            cfg['usb_port_id'] = usb_port_override
        selected_cameras[role] = cfg

    actions = []
    try:
        port_to_serial = _scan_realsense_devices()
    except RuntimeError as error:
        port_to_serial = {}
        actions.append(LogInfo(msg=(
            "WARNING: RealSense startup scan failed "
            f"({str(error).splitlines()[0]}); starting camera nodes by USB "
            "port so they can wait for the hardware"
        )))
    serials = _resolve_camera_serials(
        selected_cameras,
        port_to_serial,
        allow_missing=True,
    )

    for index, role in enumerate(selected):
        cfg = selected_cameras[role]
        serial_no = serials.get(role)
        if serial_no:
            message = (
                f"Resolved {role}: usb_port_id={cfg['usb_port_id']} "
                f"serial_no={serial_no}"
            )
        else:
            message = (
                f"WARNING: {role} was not available during startup scan; "
                f"starting with usb_port_id={cfg['usb_port_id']} and waiting "
                "for the device"
            )
        actions.append(LogInfo(msg=message))
        camera_actions = [_realsense_include(cfg, serial_no=serial_no)]
        depth_filter = cfg.get('depth_obstacle_filter', {})
        if depth_filter.get('enabled', False):
            camera_actions.append(_depth_obstacle_filter(cfg))
        if index == 0:
            actions.extend(camera_actions)
        else:
            actions.append(TimerAction(
                period=camera_start_delay,
                actions=camera_actions,
            ))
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
    declare_camera_start_delay = DeclareLaunchArgument(
        'camera_start_delay',
        default_value='2.0',
        description='Delay in seconds before starting the second camera',
    )

    return LaunchDescription([
        declare_camera,
        declare_usb_port,
        declare_camera_start_delay,
        OpaqueFunction(function=_launch_setup),
    ])
