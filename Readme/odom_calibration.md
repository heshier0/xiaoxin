# 轮速里程计标定流程

适用范围：此页保留旧机器人 `192.168.88.75` 的标定记录与命令。当前仓库 `wheel_odometry_ekf.launch.py` 默认轮距为 `0.349 m`，EKF `imu0_config` 全为 `false`；IMU 可独立作为测量参考，但当前 `/odom` 不融合 IMU。`ROS_DOMAIN_ID=29` 和 `/home/user/robot_xiaoxin_ws` 也应按目标机 unit 修改。

本文记录差速轮速里程计的 yaw 标定方法。当前机器人轮速里程计由 `/foot_state` 积分生成 `/wheel_odom`，随后由 `robot_localization` EKF 发布 `/odom`；当前 EKF 的 IMU 观测全部关闭。

## 适用范围

- 标定 `wheel_odom_from_foot` 的轮距参数 `wheel_base_m`。
- 改善原地旋转、转向时 `/wheel_odom` 的 yaw/yaw_rate 精度。
- 结合已标定 IMU 的 `angular_velocity.z` 作为旋转参考。

本文不覆盖直线距离/轮径比例标定。直线比例需要外部真实距离参考，例如让机器人走 1m 后人工测量实际距离。

## 当前参数位置

主要代码：

```text
src/navigation/slam_control/slam_control/wheel_odom_from_foot.py
```

主要 launch：

```text
src/navigation/slam_control/launch/wheel_odometry_ekf.launch.py
src/navigation/slam_control/launch/localization.launch.py
```

EKF 配置：

```text
src/navigation/slam_control/params/ekf_odom.yaml
```

## 标定前准备

1. 确认机器人周围留出安全空间。
2. 确认机器人空闲：

```bash
ssh user@192.168.88.75 "curl -s --max-time 3 http://127.0.0.1:2333/nav_state"
```

3. 确认话题和当前轮距参数：

```bash
ssh user@192.168.88.75 "export ROS_DOMAIN_ID=29; source /opt/ros/humble/setup.bash >/dev/null 2>&1; source /home/user/robot_xiaoxin_ws/install/setup.bash >/dev/null 2>&1; ros2 param get /wheel_odom_from_foot wheel_base_m; ros2 topic list | grep -E '^/cmd_vel_pre_collision$|^/cmd_vel$|^/wheel_odom$|^/odom$|^/imu/data_raw$'"
```

4. 确认 IMU 已完成静态零偏标定，并核对 EKF 当前是否使用 IMU：

```bash
ssh user@192.168.88.75 "export ROS_DOMAIN_ID=29; source /opt/ros/humble/setup.bash >/dev/null 2>&1; source /home/user/robot_xiaoxin_ws/install/setup.bash >/dev/null 2>&1; ros2 param get /ekf_filter_node imu0_config; ros2 topic echo /imu/data_raw --once --field angular_velocity_covariance"
```

当前仓库 `imu0_config` 应全部为 `False`；下面是旧现场曾使用的 gyro-z 融合配置，仅作为历史对照：

```text
[False, False, False,
 False, False, False,
 False, False, False,
 False, False, True,
 False, False, False]
```

## 标定原理

差速轮速里程计的旋转增量：

```text
d_yaw = (right_wheel_delta - left_wheel_delta) / wheel_base_m
```

如果 `wheel_base_m` 偏大，轮速里程计会低估旋转角度；如果 `wheel_base_m` 偏小，轮速里程计会高估旋转角度。

用 IMU gyro-z 积分得到参考旋转角：

```text
imu_yaw = integral(imu.angular_velocity.z dt)
```

用 `/wheel_odom.twist.twist.angular.z` 积分得到轮速旋转角：

```text
wheel_yaw = integral(wheel_odom.twist.twist.angular.z dt)
```

新轮距估算：

```text
new_wheel_base = old_wheel_base * wheel_yaw / imu_yaw
```

建议正向和反向各测一次，取中间值，抵消零偏和延迟影响。

## 测试脚本

把下面脚本保存为机器人上的 `/tmp/odom_spin_calib.py`：

```python
#!/usr/bin/env python3
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu


def yaw_from_quat(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


def angle_delta(a, b):
    d = b - a
    while d > math.pi:
        d -= 2.0 * math.pi
    while d < -math.pi:
        d += 2.0 * math.pi
    return d


class SpinCalib(Node):
    def __init__(self, cmd_topic, angular_z, rotate_sec, settle_sec):
        super().__init__('odom_spin_calib')
        self.cmd_topic = cmd_topic
        self.angular_z = float(angular_z)
        self.rotate_sec = float(rotate_sec)
        self.settle_sec = float(settle_sec)
        self.pub = self.create_publisher(Twist, cmd_topic, 10)
        self.wheel_samples = []
        self.odom_samples = []
        self.imu_samples = []
        self.cmd_samples = []
        best_effort_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, '/wheel_odom', self._wheel_cb, best_effort_qos)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 50)
        self.create_subscription(Imu, '/imu/data_raw', self._imu_cb, best_effort_qos)

    def _stamp(self):
        return time.monotonic()

    def _wheel_cb(self, msg):
        self.wheel_samples.append((
            self._stamp(),
            yaw_from_quat(msg.pose.pose.orientation),
            float(msg.twist.twist.angular.z),
            float(msg.twist.twist.linear.x),
        ))

    def _odom_cb(self, msg):
        self.odom_samples.append((
            self._stamp(),
            yaw_from_quat(msg.pose.pose.orientation),
            float(msg.twist.twist.angular.z),
            float(msg.twist.twist.linear.x),
        ))

    def _imu_cb(self, msg):
        self.imu_samples.append((
            self._stamp(),
            float(msg.angular_velocity.z),
        ))

    def publish_cmd(self, wz):
        msg = Twist()
        msg.angular.z = float(wz)
        self.pub.publish(msg)
        self.cmd_samples.append((self._stamp(), float(wz)))

    def spin_for(self, duration, wz):
        deadline = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < deadline:
            self.publish_cmd(wz)
            rclpy.spin_once(self, timeout_sec=0.02)
            time.sleep(0.05)

    def stop(self, duration=0.8):
        self.spin_for(duration, 0.0)


def integrate_imu(samples, start_t, end_t):
    selected = [(t, wz) for t, wz in samples if start_t <= t <= end_t]
    if len(selected) < 2:
        return None
    total = 0.0
    prev_t, prev_wz = selected[0]
    for t, wz in selected[1:]:
        dt = t - prev_t
        total += 0.5 * (prev_wz + wz) * dt
        prev_t, prev_wz = t, wz
    return total


def integrate_twist(samples, start_t, end_t):
    selected = [(t, wz) for t, _yaw, wz, _vx in samples if start_t <= t <= end_t]
    if len(selected) < 2:
        return None
    total = 0.0
    prev_t, prev_wz = selected[0]
    for t, wz in selected[1:]:
        dt = t - prev_t
        total += 0.5 * (prev_wz + wz) * dt
        prev_t, prev_wz = t, wz
    return total


def yaw_delta(samples, start_t, end_t):
    selected = [(t, yaw) for t, yaw, _wz, _vx in samples if start_t <= t <= end_t]
    if len(selected) < 2:
        return None
    total = 0.0
    prev = selected[0][1]
    for _t, yaw in selected[1:]:
        total += angle_delta(prev, yaw)
        prev = yaw
    return total


def mean_twist(samples, start_t, end_t):
    vals = [(wz, vx) for t, _yaw, wz, vx in samples if start_t <= t <= end_t]
    if not vals:
        return {'count': 0, 'mean_wz': None, 'mean_vx': None}
    return {
        'count': len(vals),
        'mean_wz': sum(v[0] for v in vals) / len(vals),
        'mean_vx': sum(v[1] for v in vals) / len(vals),
    }


def main():
    cmd_topic = sys.argv[1] if len(sys.argv) > 1 else '/cmd_vel_pre_collision'
    angular_z = float(sys.argv[2]) if len(sys.argv) > 2 else 0.18
    rotate_sec = float(sys.argv[3]) if len(sys.argv) > 3 else 8.0
    settle_sec = float(sys.argv[4]) if len(sys.argv) > 4 else 2.0

    rclpy.init()
    node = SpinCalib(cmd_topic, angular_z, rotate_sec, settle_sec)

    node.stop(1.0)
    node.spin_for(settle_sec, 0.0)
    start_t = time.monotonic()
    node.spin_for(rotate_sec, angular_z)
    end_t = time.monotonic()
    node.stop(1.0)
    node.spin_for(settle_sec, 0.0)
    node.stop(0.5)

    wheel_yaw = yaw_delta(node.wheel_samples, start_t, end_t)
    odom_yaw = yaw_delta(node.odom_samples, start_t, end_t)
    imu_yaw = integrate_imu(node.imu_samples, start_t, end_t)
    wheel_twist_yaw = integrate_twist(node.wheel_samples, start_t, end_t)
    odom_twist_yaw = integrate_twist(node.odom_samples, start_t, end_t)

    result = {
        'cmd_topic': cmd_topic,
        'commanded_angular_z_rad_s': angular_z,
        'rotate_sec': rotate_sec,
        'expected_yaw_rad': angular_z * rotate_sec,
        'wheel_yaw_delta_rad': wheel_yaw,
        'odom_yaw_delta_rad': odom_yaw,
        'imu_yaw_integral_rad': imu_yaw,
        'wheel_twist_yaw_integral_rad': wheel_twist_yaw,
        'odom_twist_yaw_integral_rad': odom_twist_yaw,
        'wheel_twist': mean_twist(node.wheel_samples, start_t, end_t),
        'odom_twist': mean_twist(node.odom_samples, start_t, end_t),
        'sample_counts': {
            'wheel_odom': len(node.wheel_samples),
            'odom': len(node.odom_samples),
            'imu': len(node.imu_samples),
        },
    }
    print(json.dumps(result, indent=2, sort_keys=True))

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

传到机器人：

```bash
scp -o StrictHostKeyChecking=no /tmp/odom_spin_calib.py user@192.168.88.75:/tmp/odom_spin_calib.py
```

## 执行正反向旋转测试

小角度低速测试：

```bash
ssh user@192.168.88.75 "export ROS_DOMAIN_ID=29; source /opt/ros/humble/setup.bash >/dev/null 2>&1; source /home/user/robot_xiaoxin_ws/install/setup.bash >/dev/null 2>&1; echo POSITIVE; python3 /tmp/odom_spin_calib.py /cmd_vel_pre_collision 0.18 8 2; echo NEGATIVE; python3 /tmp/odom_spin_calib.py /cmd_vel_pre_collision -0.18 8 2"
```

参数含义：

```text
/cmd_vel_pre_collision  碰撞监控输入；绕过速度复用与平滑，仅用于隔离标定
0.18 / -0.18            低速旋转角速度，单位 rad/s
8                       旋转持续秒数
2                       旋转前后静止等待秒数
```

测试脚本会自动：

1. 发布零速度。
2. 等待静止。
3. 发布低速旋转命令。
4. 停止机器人。
5. 输出 IMU、wheel_odom、odom 的 yaw 积分。

## 计算方法

以 `/wheel_odom.twist.twist.angular.z` 积分和 IMU gyro-z 积分为准：

```text
new_wheel_base = old_wheel_base * wheel_twist_yaw_integral_rad / imu_yaw_integral_rad
```

不要优先使用 `wheel_yaw_delta_rad` 字段。它来自 `/wheel_odom.pose.pose.orientation` 的窗口首尾差，在短时间测试中更容易受采样窗口和延迟影响。`wheel_twist_yaw_integral_rad` 更适合标定轮距。

`/odom` 是 EKF 输出，带滤波和延迟，不建议直接用短窗口 `/odom` 首尾 yaw 标定轮距。`/odom` 可用于确认最终导航里程计是否稳定。

## 本次标定记录

标定前：

```text
old wheel_base_m = 0.349
```

正向测试：

```text
imu_yaw_integral_rad:          +1.2137
wheel_twist_yaw_integral_rad:  +1.0427
estimated wheel_base_m:         0.300
```

反向测试：

```text
imu_yaw_integral_rad:          -1.1604
wheel_twist_yaw_integral_rad:  -0.9872
estimated wheel_base_m:         0.297
```

最终采用：

```text
wheel_base_m = 0.298
```

## 历史写入参数（本次记录，非当前仓库）

以下代码块保留当时将轮距设为 `0.298 m` 的操作记录。当前仓库默认是 `0.349 m`；新标定应先测量当前机型的底盘轮距和轮速，再同时核对底盘控制与轮速节点参数。

修改 `wheel_odom_from_foot.py` 默认值：

```python
self.declare_parameter('wheel_base_m', 0.298)
```

修改 `wheel_odometry_ekf.launch.py`：

```python
DeclareLaunchArgument(
    'wheel_base_m',
    default_value='0.298',
    description='Must match robot_control_node wheel_base_m (m).')
```

修改 `localization.launch.py`：

```python
wheel_base_m = LaunchConfiguration('wheel_base_m', default='0.298')
```

以及：

```python
DeclareLaunchArgument(
    'wheel_base_m',
    default_value='0.298',
    description='Must match robot_control_node wheel_base_m (m).')
```

## 编译与部署

本地编译：

```bash
colcon build --merge-install --packages-select slam_control
```

同步到机器人：

```bash
scp -o StrictHostKeyChecking=no \
  src/navigation/slam_control/slam_control/wheel_odom_from_foot.py \
  src/navigation/slam_control/launch/wheel_odometry_ekf.launch.py \
  src/navigation/slam_control/launch/localization.launch.py \
  user@192.168.88.75:/tmp/
```

机器人端编译并重启：

```bash
ssh user@192.168.88.75 "cp /tmp/wheel_odom_from_foot.py /home/user/robot_xiaoxin_ws/src/navigation/slam_control/slam_control/wheel_odom_from_foot.py && cp /tmp/wheel_odometry_ekf.launch.py /home/user/robot_xiaoxin_ws/src/navigation/slam_control/launch/wheel_odometry_ekf.launch.py && cp /tmp/localization.launch.py /home/user/robot_xiaoxin_ws/src/navigation/slam_control/launch/localization.launch.py && cd /home/user/robot_xiaoxin_ws && source /opt/ros/humble/setup.bash >/dev/null 2>&1 && colcon build --merge-install --packages-select slam_control && sudo systemctl kill -s SIGKILL xiaoxin.service || true && sleep 1 && sudo systemctl reset-failed xiaoxin.service || true && sudo systemctl start xiaoxin.service"
```

## 复测

确认新参数生效：

```bash
ssh user@192.168.88.75 "sleep 5; systemctl is-active xiaoxin.service; export ROS_DOMAIN_ID=29; source /opt/ros/humble/setup.bash >/dev/null 2>&1; source /home/user/robot_xiaoxin_ws/install/setup.bash >/dev/null 2>&1; ros2 param get /wheel_odom_from_foot wheel_base_m"
```

期望：

```text
Double value is: 0.298
```

复测正反向：

```bash
ssh user@192.168.88.75 "export ROS_DOMAIN_ID=29; source /opt/ros/humble/setup.bash >/dev/null 2>&1; source /home/user/robot_xiaoxin_ws/install/setup.bash >/dev/null 2>&1; echo POSITIVE_AFTER; python3 /tmp/odom_spin_calib.py /cmd_vel_pre_collision 0.18 8 2; echo NEGATIVE_AFTER; python3 /tmp/odom_spin_calib.py /cmd_vel_pre_collision -0.18 8 2"
```

本次复测：

```text
正向:
  imu_yaw_integral_rad:         +1.143
  wheel_twist_yaw_integral_rad: +1.114
  error: about -2.6%

反向:
  imu_yaw_integral_rad:         -1.161
  wheel_twist_yaw_integral_rad: -1.211
  error: about +4.3%
```

正反平均接近 1%，比标定前明显改善。

## 停车确认

测试完成后确认机器人空闲、速度为 0：

```bash
ssh user@192.168.88.75 "curl -s --max-time 3 http://127.0.0.1:2333/nav_state; export ROS_DOMAIN_ID=29; source /opt/ros/humble/setup.bash >/dev/null 2>&1; source /home/user/robot_xiaoxin_ws/install/setup.bash >/dev/null 2>&1; timeout 5 ros2 topic echo /cmd_vel --once --field angular"
```

期望：

```text
state: IDLE
angular.z: 0.0
```

## 后续直线标定

转向/yaw 标定完成后，若要标定直线距离，需要外部真实距离参考：

1. 让机器人低速直行，例如命令 1m。
2. 记录 `/wheel_odom` 和 `/odom` 的 x 增量。
3. 人工测量实际移动距离。
4. 根据实际距离与里程计距离的比例，调整轮径/编码器距离换算比例。

当前代码里 `/foot_state` 的左右轮 `pos` 已经以 mm 为单位输入 `wheel_odom_from_foot.py`，直线比例若偏差明显，需要继续向底盘反馈或 `foot_state` 生成链路查找比例参数。

