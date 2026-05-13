#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
import math
from math import sin, cos, pi
import numpy as np


class FakeLocalizitionNode(Node):
    def __init__(self):
        super().__init__('fake_localizition_node')
        
        # 参数
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('map_frame_id', 'map')
        self.declare_parameter('base_frame_id', 'base_link')
        self.declare_parameter('publish_rate', 50.0)  # Hz
        
        self.publish_tf = self.get_parameter('publish_tf').value
        self.odom_frame_id = self.get_parameter('odom_frame_id').value
        self.map_frame_id = self.get_parameter('map_frame_id').value
        self.base_frame_id = self.get_parameter('base_frame_id').value
        publish_rate = self.get_parameter('publish_rate').value
        
        # 状态变量
        self.x = 0.0  # x位置 (米)
        self.y = 0.0  # y位置 (米)
        self.theta = 0.0  # 朝向 (弧度)
        self.last_time = self.get_clock().now()
        
        # 速度命令
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0
        
        # 订阅者 - 监听cmd_vel话题
        self.cmd_vel_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10)

        # initialpose（RViz 2D Pose Estimate）
        self.initialpose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/initialpose',
            self.initialpose_callback,
            10)

        # odom
        self.odom_pub = self.create_publisher(
            Odometry,
            '/odom',
            10)

        # TF
        self.tf_broadcaster = TransformBroadcaster(self)

        # 定时发布
        self.timer = self.create_timer(1.0 / publish_rate, self.update_odometry)

        self.get_logger().info('Simple Odometry Node 已启动')
        self.get_logger().info('监听: /cmd_vel  和  /initialpose')
        # self.get_logger().info(f'发布TF: {self.map_frame_id} -> {self.odom_frame_id}')

    # ====================== 回调 ======================
    def cmd_vel_callback(self, msg: Twist):
        self.linear_velocity = msg.linear.x
        self.angular_velocity = msg.angular.z

    def initialpose_callback(self, msg: PoseWithCovarianceStamped):
        """接收 RViz 设置的初始位姿并重置里程计原点"""
        pose = msg.pose.pose

        # 从四元数提取 yaw
        q = pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        # 重置内部状态
        self.x = pose.position.x
        self.y = pose.position.y
        self.theta = yaw

        # 重置时间戳，防止 dt 出现巨大跳变
        self.last_time = self.get_clock().now()

        # 速度清零（防止残留旧速度导致瞬间跳变）
        self.linear_velocity = 0.0
        self.angular_velocity = 0.0

        self.get_logger().info(
            f'里程计已重置到初始位姿: '
            f'x={self.x:.3f} m, y={self.y:.3f} m, θ={math.degrees(self.theta):.1f}°'
        )

    # ====================== 里程计积分 ======================
    def update_odometry(self):
        """更新并发布里程计信息"""
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9  # 转换为秒
        
        if dt <= 0:
            return
        
        # 积分计算新位置
        if abs(self.angular_velocity) < 0.0001:
            # 直线运动
            self.x += self.linear_velocity * cos(self.theta) * dt
            self.y += self.linear_velocity * sin(self.theta) * dt
            self.theta += self.angular_velocity * dt
        else:
            # 曲线运动
            delta_theta = self.angular_velocity * dt
            self.theta += delta_theta
            
            if abs(self.linear_velocity) > 0.001:
                # 计算圆弧运动的位移
                radius = self.linear_velocity / self.angular_velocity
                self.x += radius * (sin(self.theta) - sin(self.theta - delta_theta))
                self.y += -radius * (cos(self.theta) - cos(self.theta - delta_theta))
        
        # 规范化角度到 [-pi, pi]
        self.theta = self.normalize_angle(self.theta)
        
        # 发布里程计消息
        self.publish_odometry(current_time)
        
        # 发布TF变换
        self.publish_tf_transform(current_time)
        
        self.last_time = current_time
        
        # 定期输出位置信息
        # if int(current_time.nanoseconds / 1e9) % 5 == 0:  # 每5秒输出一次
            # self.get_logger().info(f'当前位置: x={self.x:.2f}m, y={self.y:.2f}m, θ={math.degrees(self.theta):.1f}°')
    
    def publish_odometry(self, current_time):
        """发布Odometry消息"""
        odom_msg = Odometry()
        odom_msg.header.stamp = current_time.to_msg()
        odom_msg.header.frame_id = self.odom_frame_id
        odom_msg.child_frame_id = self.base_frame_id
        
        # 设置位置
        odom_msg.pose.pose.position.x = self.x
        odom_msg.pose.pose.position.y = self.y
        odom_msg.pose.pose.position.z = 0.0
        
        # 设置朝向（四元数）
        odom_msg.pose.pose.orientation.x = 0.0
        odom_msg.pose.pose.orientation.y = 0.0
        odom_msg.pose.pose.orientation.z = sin(self.theta / 2)
        odom_msg.pose.pose.orientation.w = cos(self.theta / 2)
        
        # 设置位置协方差
        odom_msg.pose.covariance = self.get_pose_covariance()
        
        # 设置速度
        odom_msg.twist.twist.linear.x = self.linear_velocity
        odom_msg.twist.twist.linear.y = 0.0
        odom_msg.twist.twist.angular.z = self.angular_velocity
        
        # 设置速度协方差
        odom_msg.twist.covariance = self.get_twist_covariance()
        
        self.odom_pub.publish(odom_msg)
    
    def publish_tf_transform(self, current_time):
        """发布TF变换"""
        # 发布 odom -> bask_link 变换
        transform = TransformStamped()
        transform.header.stamp = current_time.to_msg()
        transform.header.frame_id = self.odom_frame_id
        transform.child_frame_id = self.base_frame_id
        
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.translation.z = 0.0
        
        transform.transform.rotation.x = 0.0
        transform.transform.rotation.y = 0.0
        transform.transform.rotation.z = sin(self.theta / 2)
        transform.transform.rotation.w = cos(self.theta / 2)

        # 发布 map -> odom 变换（假设map和odom对齐）
        odom_to_map = TransformStamped()
        odom_to_map.header.stamp = current_time.to_msg()
        odom_to_map.header.frame_id = self.map_frame_id
        odom_to_map.child_frame_id = self.odom_frame_id
        
        odom_to_map.transform.translation.x = 0.0  # map和odom通常对齐
        odom_to_map.transform.translation.y = 0.0
        odom_to_map.transform.translation.z = 0.0
        
        odom_to_map.transform.rotation.x = 0.0
        odom_to_map.transform.rotation.y = 0.0
        odom_to_map.transform.rotation.z = 0.0
        odom_to_map.transform.rotation.w = 1.0
            
        self.tf_broadcaster.sendTransform(transform)
        self.tf_broadcaster.sendTransform(odom_to_map)
    
    def get_pose_covariance(self):
        """获取位置协方差矩阵"""
        covariance = np.zeros(36)
        covariance[0] = 0.01  # x方差
        covariance[7] = 0.01  # y方差
        covariance[35] = 0.02  # 朝向方差
        return covariance.tolist()
    
    def get_twist_covariance(self):
        """获取速度协方差矩阵"""
        covariance = np.zeros(36)
        covariance[0] = 0.1  # 线速度x方差
        covariance[35] = 0.1  # 角速度z方差
        return covariance.tolist()
    
    def normalize_angle(self, angle):
        """规范化角度到 [-pi, pi]"""
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

def main(args=None):
    rclpy.init(args=args)
    node = FakeLocalizitionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()