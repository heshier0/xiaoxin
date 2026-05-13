import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # 1. 定义 LaunchConfiguration 对象来引用参数
    serial_no_arg = LaunchConfiguration('serial_no')

    # 2. 声明该参数，并设置默认值
    declare_serial_no_cmd = DeclareLaunchArgument(
        'serial_no',
        default_value='_243422072589',
        description='Serial number of the RealSense camera'
    )

    driver_config = os.path.join(get_package_share_directory('slam_control'), 'params', 'lslidar_x10.yaml')
    
    lslidar_node = Node(
        package='lslidar_driver',
        executable='lslidar_driver_node',
        name='lslidar_driver_node',
        namespace='x10',
        parameters=[driver_config],
        remappings=[('/x10/scan', '/scan')],
        output='screen'
    )

    tf_base_laser = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser',
        arguments=['0.29374', '-0.003', '0', '0', '0', '3.14159', 'base_link', 'laser_link'],
        output='screen'
    )

    tf_base_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_imu',
        arguments=['0.0', '0.0', '0', '0', '0', '0.0', 'base_link', 'gyro_link'],
        output='screen',
    )

    # # 安锐星机器人下相机
    # rs_launch_dir = os.path.join(get_package_share_directory('realsense2_camera'), 'launch')
    # realsense_node = IncludeLaunchDescription(
    #         PythonLaunchDescriptionSource([os.path.join(rs_launch_dir, 'rs_launch.py')]),
    #         launch_arguments={
    #             'camera_name': 'camera_lower',
    #             'serial_no': serial_no_arg, # 3. 在这里引用变量
    #             'enable_gyro': 'true',
    #             'enable_accel': 'true',
    #             'unite_imu_method': '2', 
    #             'enable_sync': 'true',
    #             'global_time_enabled': 'true',
    #             'pointcloud.enable': 'false',
    #         }.items(),
    #     )

    # tf_base_camera = Node(
    #     package='tf2_ros',
    #     executable='static_transform_publisher',
    #     name='base_to_camera_lower',
    #     arguments=['0.342', '0.0', '0', '0', '0.349', '0', 'base_link', 'camera_lower_link'],
    #     output='screen'
    # )

    ld = LaunchDescription()
    
    # 4. 务必将声明参数的 Action 添加到 LaunchDescription
    ld.add_action(declare_serial_no_cmd)
    
    ld.add_action(tf_base_laser)
    ld.add_action(lslidar_node)
    ld.add_action(tf_base_imu)
    # ld.add_action(realsense_node)
    # ld.add_action(tf_base_camera)

    return ld
