from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # 1. base_link -> 相机外壳 (向下俯视 20度)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            # x, y, z, yaw, pitch, roll
            arguments=['0.342', '0.0', '0.0', '0.0', '0.37', '-0.02', 'base_link', 'camera_lower_link']
        ),
        # 2. 相机外壳 -> Gyro 硬件中心
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['-0.01174', '-0.00552', '0.0051', '0.0', '0.0', '0.0', 'camera_lower_link', 'camera_lower_gyro_frame']
        ),

        # 3. Gyro -> IMU 逻辑框架 (两者重合)
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0.0', '0.0', '0.0', '0.0', '0.0', '0.0', 'camera_lower_gyro_frame', 'camera_lower_imu_frame']
        ),

        # 4. IMU 逻辑框架 -> IMU 光学坐标系
        # 参数: x y z qx qy qz qw frame_id child_frame_id
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            arguments=['0.0', '0.0', '0.0', '-0.5', '0.5', '-0.5', '0.5', 'camera_lower_imu_frame', 'camera_lower_imu_optical_frame']
        ),

        # 5. base_link -> 激光雷达 
        Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_laser',
        arguments=['0.29374', '-0.003', '0', '0', '0', '3.14159', 'base_link', 'laser_link'],
        output='screen'
    )
    ])
