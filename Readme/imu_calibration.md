# IMU 静态标定流程

适用范围：该页的 `192.168.88.75`、`ROS_DOMAIN_ID=29`、`/home/user/robot_xiaoxin_ws` 与采样结果是历史标定现场值。当前 Debian 包脚本默认 `ROS_DOMAIN_ID=31`，部署路径为 `/opt/robot-xiaoxin`；运行命令前按目标机 unit 和实际工作区替换。当前 `ekf_odom.yaml` 的 `imu0_config` 全为 `false`，标定 IMU 并不表示 EKF 已融合它。

本文记录 YESENSE IMU 的静态零偏标定流程，适用于机器人静止放置时标定 `/imu/data_raw` 的陀螺仪零偏、检查加速度重力方向，并把结果写入 `yesense_std_ros2` 驱动配置。

## 适用范围

- 标定陀螺仪静止零偏 `angular_velocity`。
- 检查 IMU 静止噪声、采样频率、加速度重力模长。
- 检查 IMU 安装姿态是否有明显 roll/pitch 倾斜。
- 修正 `/imu/data_raw` 的 covariance，避免发布全 0 协方差。

不建议仅凭一次静态采样补偿加速度 x/y/z 偏置。静止时 x/y 分量通常包含安装倾角，不一定是加速度计 bias。完整加速度计 scale/bias 需要六面或多姿态标定。

## 标定前准备

1. 确认机器人静止，不要推动车体。
2. 确认服务运行：

```bash
ssh user@192.168.88.75 "systemctl is-active xiaoxin.service"
```

3. 确认 IMU 话题存在：

```bash
ssh user@192.168.88.75 "export ROS_DOMAIN_ID=29; source /opt/ros/humble/setup.bash >/dev/null 2>&1; source /home/user/robot_xiaoxin_ws/install/setup.bash >/dev/null 2>&1; ros2 topic info /imu/data_raw"
```

4. 看一帧数据：

```bash
ssh user@192.168.88.75 "export ROS_DOMAIN_ID=29; source /opt/ros/humble/setup.bash >/dev/null 2>&1; source /home/user/robot_xiaoxin_ws/install/setup.bash >/dev/null 2>&1; timeout 5 ros2 topic echo /imu/data_raw --once"
```

静止时加速度模长应接近 `9.8 m/s^2`，陀螺仪三个轴应接近 0。

## 采样脚本

把下面脚本保存为机器人上的 `/tmp/imu_static_calib.py`：

```python
#!/usr/bin/env python3
import json
import math
import statistics
import sys
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu


class ImuStaticSampler(Node):
    def __init__(self, topic, duration):
        super().__init__('imu_static_calib_sampler')
        self.duration = float(duration)
        self.samples = []
        self.start = time.monotonic()
        self.create_subscription(Imu, topic, self._cb, 50)

    def _cb(self, msg):
        self.samples.append((
            float(msg.angular_velocity.x),
            float(msg.angular_velocity.y),
            float(msg.angular_velocity.z),
            float(msg.linear_acceleration.x),
            float(msg.linear_acceleration.y),
            float(msg.linear_acceleration.z),
            float(msg.orientation.x),
            float(msg.orientation.y),
            float(msg.orientation.z),
            float(msg.orientation.w),
        ))


def stats(values):
    if not values:
        return {'mean': None, 'std': None, 'min': None, 'max': None}
    return {
        'mean': statistics.fmean(values),
        'std': statistics.pstdev(values) if len(values) > 1 else 0.0,
        'min': min(values),
        'max': max(values),
    }


def main():
    topic = sys.argv[1] if len(sys.argv) > 1 else '/imu/data_raw'
    duration = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0
    rclpy.init()
    node = ImuStaticSampler(topic, duration)
    deadline = time.monotonic() + duration
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    samples = node.samples
    node.destroy_node()
    rclpy.shutdown()

    cols = list(zip(*samples)) if samples else [[] for _ in range(10)]
    result = {
        'topic': topic,
        'duration_sec': duration,
        'sample_count': len(samples),
        'sample_rate_hz': len(samples) / duration if duration > 0 else 0.0,
        'angular_velocity_rad_s': {
            'x': stats(cols[0]),
            'y': stats(cols[1]),
            'z': stats(cols[2]),
        },
        'linear_acceleration_m_s2': {
            'x': stats(cols[3]),
            'y': stats(cols[4]),
            'z': stats(cols[5]),
        },
        'orientation_quat': {
            'x': stats(cols[6]),
            'y': stats(cols[7]),
            'z': stats(cols[8]),
            'w': stats(cols[9]),
        },
    }
    if samples:
        ax = result['linear_acceleration_m_s2']['x']['mean']
        ay = result['linear_acceleration_m_s2']['y']['mean']
        az = result['linear_acceleration_m_s2']['z']['mean']
        result['accel_norm_mean_m_s2'] = math.sqrt(ax * ax + ay * ay + az * az)
        result['tilt_from_accel_rad'] = {
            'roll_about_x': math.atan2(ay, az),
            'pitch_about_y': math.atan2(-ax, math.sqrt(ay * ay + az * az)),
        }
    print(json.dumps(result, indent=2, sort_keys=True))


if __name__ == '__main__':
    main()
```

也可以从本机传过去：

```bash
scp -o StrictHostKeyChecking=no /tmp/imu_static_calib.py user@192.168.88.75:/tmp/imu_static_calib.py
```

## 静态采样

先采 10 秒确认脚本正常退出：

```bash
ssh user@192.168.88.75 "export ROS_DOMAIN_ID=29; source /opt/ros/humble/setup.bash >/dev/null 2>&1; source /home/user/robot_xiaoxin_ws/install/setup.bash >/dev/null 2>&1; python3 /tmp/imu_static_calib.py /imu/data_raw 10"
```

正式采 30 秒：

```bash
ssh user@192.168.88.75 "export ROS_DOMAIN_ID=29; source /opt/ros/humble/setup.bash >/dev/null 2>&1; source /home/user/robot_xiaoxin_ws/install/setup.bash >/dev/null 2>&1; python3 /tmp/imu_static_calib.py /imu/data_raw 30"
```

关注输出：

- `sample_rate_hz`：YESENSE 当前约 `200 Hz`。
- `angular_velocity_rad_s.*.mean`：陀螺仪静止零偏。
- `angular_velocity_rad_s.*.std`：静止噪声。
- `accel_norm_mean_m_s2`：应接近 `9.8`。
- `tilt_from_accel_rad`：由重力方向估算的安装 roll/pitch。

## 本次标定结果

本次 30 秒静态采样结果：

```text
sample_count: 6001
sample_rate_hz: 200.03

gyro bias:
  x: +0.001804620 rad/s
  y: -0.000433736 rad/s
  z: +0.000016077 rad/s

gyro std:
  x: 0.000955348 rad/s
  y: 0.000896822 rad/s
  z: 0.000775138 rad/s

acc mean:
  x: -0.044540 m/s^2
  y: -0.191659 m/s^2
  z: +9.798311 m/s^2

acc norm mean: 9.800286 m/s^2

tilt from accel:
  roll_about_x:  -0.019558 rad ~= -1.12 deg
  pitch_about_y: +0.004545 rad ~= +0.26 deg
```

## 写入驱动参数

驱动文件：

```text
src/drivers/yesense_ros2/yesense_std_ros2/src/yesense_node.cpp
```

应支持以下参数：

```cpp
this->declare_parameter<double>("gyro_bias_x_rad_s", 0.0);
this->declare_parameter<double>("gyro_bias_y_rad_s", 0.0);
this->declare_parameter<double>("gyro_bias_z_rad_s", 0.0);
this->declare_parameter<double>("angular_velocity_covariance_x", 0.02);
this->declare_parameter<double>("angular_velocity_covariance_y", 0.02);
this->declare_parameter<double>("angular_velocity_covariance_z", 0.03);
this->declare_parameter<double>("linear_acceleration_covariance_x", 0.04);
this->declare_parameter<double>("linear_acceleration_covariance_y", 0.04);
this->declare_parameter<double>("linear_acceleration_covariance_z", 0.04);
```

发布 ROS `sensor_msgs/msg/Imu` 时，陀螺仪应扣除 bias：

```cpp
imu_ros_data.angular_velocity.x = result->gyro.x / DEG_TO_RAD_FACTOR - gyro_bias_x_rad_s;
imu_ros_data.angular_velocity.y = result->gyro.y / DEG_TO_RAD_FACTOR - gyro_bias_y_rad_s;
imu_ros_data.angular_velocity.z = result->gyro.z / DEG_TO_RAD_FACTOR - gyro_bias_z_rad_s;
```

并发布 covariance：

```cpp
imu_ros_data.orientation_covariance[0] = -1.0;
imu_ros_data.angular_velocity_covariance[0] = angular_velocity_covariance_x;
imu_ros_data.angular_velocity_covariance[4] = angular_velocity_covariance_y;
imu_ros_data.angular_velocity_covariance[8] = angular_velocity_covariance_z;
imu_ros_data.linear_acceleration_covariance[0] = linear_acceleration_covariance_x;
imu_ros_data.linear_acceleration_covariance[4] = linear_acceleration_covariance_y;
imu_ros_data.linear_acceleration_covariance[8] = linear_acceleration_covariance_z;
```

配置文件：

```text
src/drivers/yesense_ros2/yesense_std_ros2/config/yesense_config.yaml
```

写入本次标定值：

```yaml
yesense_pub:
    ros__parameters:
        serial_port: "/dev/wheeltec_IMU"
        baud_rate: 460800
        frame_id: "gyro_link"
        driver_type: "linux_serial"
        imu_topic_ros: "imu/data_raw"
        imu_topic: "imu_data"
        gyro_bias_x_rad_s: 0.001804620
        gyro_bias_y_rad_s: -0.000433736
        gyro_bias_z_rad_s: 0.000016077
        angular_velocity_covariance_x: 0.00001
        angular_velocity_covariance_y: 0.00001
        angular_velocity_covariance_z: 0.00001
        linear_acceleration_covariance_x: 0.00010
        linear_acceleration_covariance_y: 0.00010
        linear_acceleration_covariance_z: 0.00010
```

协方差不要写 0。`1e-5` / `1e-4` 是基于静态噪声上调后的保守值，给机器人运行时振动留余量。

## 编译与部署

本地编译：

```bash
colcon build --merge-install --packages-select yesense_std_ros2
```

同步到机器人：

```bash
scp -o StrictHostKeyChecking=no \
  src/drivers/yesense_ros2/yesense_std_ros2/src/yesense_node.cpp \
  src/drivers/yesense_ros2/yesense_std_ros2/config/yesense_config.yaml \
  user@192.168.88.75:/tmp/
```

机器人端编译并重启服务：

```bash
ssh user@192.168.88.75 "cp /tmp/yesense_node.cpp /home/user/robot_xiaoxin_ws/src/drivers/yesense_ros2/yesense_std_ros2/src/yesense_node.cpp && cp /tmp/yesense_config.yaml /home/user/robot_xiaoxin_ws/src/drivers/yesense_ros2/yesense_std_ros2/config/yesense_config.yaml && cd /home/user/robot_xiaoxin_ws && source /opt/ros/humble/setup.bash >/dev/null 2>&1 && colcon build --merge-install --packages-select yesense_std_ros2 && sudo systemctl kill -s SIGKILL xiaoxin.service || true && sleep 1 && sudo systemctl reset-failed xiaoxin.service || true && sudo systemctl start xiaoxin.service"
```

## 复测

确认服务：

```bash
ssh user@192.168.88.75 "sleep 5; systemctl is-active xiaoxin.service"
```

确认 covariance 已生效：

```bash
ssh user@192.168.88.75 "export ROS_DOMAIN_ID=29; source /opt/ros/humble/setup.bash >/dev/null 2>&1; source /home/user/robot_xiaoxin_ws/install/setup.bash >/dev/null 2>&1; timeout 5 ros2 topic echo /imu/data_raw --once --field angular_velocity_covariance; timeout 5 ros2 topic echo /imu/data_raw --once --field linear_acceleration_covariance"
```

期望输出类似：

```text
[1.e-05 0.e+00 0.e+00 0.e+00 1.e-05 0.e+00 0.e+00 0.e+00 1.e-05]
[0.0001 0.     0.     0.     0.0001 0.     0.     0.     0.0001]
```

再次采 10 秒：

```bash
ssh user@192.168.88.75 "export ROS_DOMAIN_ID=29; source /opt/ros/humble/setup.bash >/dev/null 2>&1; source /home/user/robot_xiaoxin_ws/install/setup.bash >/dev/null 2>&1; python3 /tmp/imu_static_calib.py /imu/data_raw 10"
```

本次复测结果：

```text
gyro mean after calibration:
  x: +0.0000328 rad/s
  y: -0.0000081 rad/s
  z: -0.0000314 rad/s
```

这说明静态陀螺零偏已经基本扣除。

## EKF 注意事项

当前配置：

```text
src/navigation/slam_control/params/ekf_odom.yaml
```

里面 `imu0_config` 当前全部为 `false`，也就是说 EKF 暂时没有实际融合 IMU：

```yaml
imu0_config: [false, false, false,
              false, false, false,
              false, false, false,
              false, false, false,
              false, false, false]
```

因此本次标定只修正 `/imu/data_raw` 的质量，不会立刻改变导航融合行为。若后续要让 IMU 参与导航，建议先只启用 yaw rate，并做原地旋转动态验证，再决定是否融合其他量。

