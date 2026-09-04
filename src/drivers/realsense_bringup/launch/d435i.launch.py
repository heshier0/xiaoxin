"""
Intel RealSense D435i bringup by USB physical port (factory-fixed wiring).

Usage:
  # 上下两台（读 config/camera_config.yaml）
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
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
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


def _realsense_node_parameters(
        camera_cfg, usb_port_override=None, serial_no=None):
    usb_port_id = usb_port_override or camera_cfg['usb_port_id']
    rs = camera_cfg.get('realsense', {})

    # Use concrete ROS parameters rather than including rs_launch.py twice.
    # Nested includes share LaunchConfiguration names, which can make a
    # delayed camera inherit the preceding camera's serial number.
    parameters = {
        key: value for key, value in rs.items() if key != 'config_file'
    }
    parameters['camera_name'] = camera_cfg['camera_name']
    parameters['camera_namespace'] = camera_cfg['camera_namespace']
    parameters.setdefault('wait_for_device_timeout', -1.0)
    parameters.setdefault('reconnect_timeout', 6.0)
    parameters.setdefault('depth_module.depth_profile', '640x480x6')
    parameters.setdefault('rgb_camera.color_profile', '640x480x6')
    parameters.setdefault('align_depth.enable', True)
    parameters.setdefault('enable_depth', True)
    parameters.setdefault('enable_color', True)
    parameters.setdefault('enable_infra', False)
    parameters.setdefault('enable_infra1', False)
    parameters.setdefault('enable_infra2', False)
    parameters.setdefault('enable_gyro', False)
    parameters.setdefault('enable_accel', False)
    parameters.setdefault('unite_imu_method', 0)
    parameters.setdefault('enable_sync', False)
    parameters.setdefault('global_time_enabled', False)
    parameters.setdefault('publish_tf', True)
    parameters.setdefault('pointcloud.enable', False)
    parameters.setdefault('pointcloud.ordered_pc', False)
    parameters.setdefault('pointcloud.allow_no_texture_points', False)
    parameters.setdefault('rotation_filter.enable', False)
    parameters.setdefault('rotation_filter.rotation', 0.0)

    # realsense2_camera combines serial_no and usb_port_id with AND, so each
    # node must receive exactly one non-empty device selector.
    if serial_no:
        parameters['serial_no'] = f"_{serial_no}"
        parameters['usb_port_id'] = ''
    else:
        parameters['serial_no'] = ''
        parameters['usb_port_id'] = usb_port_id

    return parameters


def _realsense_node_parameter_sets(
        camera_cfg, usb_port_override=None, serial_no=None):
    parameter_sets = [
        _realsense_node_parameters(
            camera_cfg,
            usb_port_override=usb_port_override,
            serial_no=serial_no,
        )
    ]
    config_file = camera_cfg.get('realsense', {}).get('config_file')
    if not config_file:
        return parameter_sets

    if not os.path.isabs(config_file):
        config_file = os.path.join(
            get_package_share_directory('realsense_bringup'),
            'config',
            config_file,
        )
    with open(config_file, 'r', encoding='utf-8') as stream:
        config_parameters = yaml.safe_load(stream) or {}
    if not isinstance(config_parameters, dict):
        raise RuntimeError(
            f"RealSense config file must contain a parameter mapping: "
            f"{config_file}"
        )
    parameter_sets.append(config_parameters)
    return parameter_sets


def _realsense_node(camera_cfg, usb_port_override=None, serial_no=None):
    return Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        namespace=camera_cfg['camera_namespace'],
        name=camera_cfg['camera_name'],
        parameters=_realsense_node_parameter_sets(
            camera_cfg,
            usb_port_override=usb_port_override,
            serial_no=serial_no,
        ),
        output='screen',
        emulate_tty=True,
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
        camera_actions = [_realsense_node(cfg, serial_no=serial_no)]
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
