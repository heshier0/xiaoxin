#!/usr/bin/env python3

import tkinter as tk
from tkinter import ttk
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import threading

class VelocityPublisher(Node):
    def __init__(self):
        super().__init__('velocity_publisher')
        self.publisher_ = self.create_publisher(Twist, '/cmd_vel', 10)
        self.linear_speed = 0.0
        self.angular_speed = 0.0
        
    def update_velocity(self, linear, angular):
        self.linear_speed = linear
        self.angular_speed = angular
        self.publish_velocity()
        
    def publish_velocity(self):
        msg = Twist()
        msg.linear.x = self.linear_speed
        msg.angular.z = self.angular_speed
        self.publisher_.publish(msg)
        self.get_logger().info(f'Publishing: linear={self.linear_speed:.2f}, angular={self.angular_speed:.2f}')

class RobotControlUI:
    def __init__(self, root):
        self.root = root
        self.root.title("ROS2 机器人速度控制")
        self.root.geometry("300x300")
        self.root.resizable(False, False)
        
        # 速度参数
        self.linear_speed = 0.3  # m/s
        self.angular_speed = 0.3  # rad/s
        
        # Initialize ROS2 node in a separate thread
        self.ros_thread = threading.Thread(target=self.init_ros)
        self.ros_thread.daemon = True
        self.ros_thread.start()
        
        self.create_widgets()
        
    def init_ros(self):
        rclpy.init()
        self.velocity_publisher = VelocityPublisher()
        
    def create_widgets(self):
        # Main frame
        main_frame = ttk.Frame(self.root, padding="20")
        main_frame.grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S))
        
        # 标题
        title_label = ttk.Label(main_frame, text="机器人运动控制", font=("Arial", 14, "bold"))
        title_label.grid(row=0, column=0, columnspan=3, pady=(0, 20))
        
        # 速度显示
        speed_frame = ttk.Frame(main_frame)
        speed_frame.grid(row=1, column=0, columnspan=3, pady=(0, 20))
        
        self.speed_label = ttk.Label(
            speed_frame, 
            text=f"线速度: {self.linear_speed} m/s\n角速度: {self.angular_speed} rad/s",
            justify=tk.CENTER
        )
        self.speed_label.pack()
        
        # 控制按钮框架
        button_frame = ttk.Frame(main_frame)
        button_frame.grid(row=2, column=0, columnspan=3)
        
        # 前进按钮
        self.forward_btn = ttk.Button(
            button_frame, 
            text="前进", 
            width=10,
            command=lambda: self.move_robot(self.linear_speed, 0.0)
        )
        self.forward_btn.grid(row=0, column=1, pady=5, padx=5)
        
        # 左转按钮
        self.left_btn = ttk.Button(
            button_frame, 
            text="左转", 
            width=10,
            command=lambda: self.move_robot(0.0, self.angular_speed)
        )
        self.left_btn.grid(row=1, column=0, pady=5, padx=5)
        
        # 停止按钮
        self.stop_btn = ttk.Button(
            button_frame, 
            text="停止", 
            width=10,
            command=self.stop_robot,
            style="Emergency.TButton"
        )
        self.stop_btn.grid(row=1, column=1, pady=5, padx=5)
        
        # 右转按钮
        self.right_btn = ttk.Button(
            button_frame, 
            text="右转", 
            width=10,
            command=lambda: self.move_robot(0.0, -self.angular_speed)
        )
        self.right_btn.grid(row=1, column=2, pady=5, padx=5)
        
        # 后退按钮
        self.backward_btn = ttk.Button(
            button_frame, 
            text="后退", 
            width=10,
            command=lambda: self.move_robot(-self.linear_speed, 0.0)
        )
        self.backward_btn.grid(row=2, column=1, pady=5, padx=5)
        
        
        
        # 配置样式
        style = ttk.Style()
        style.configure("Emergency.TButton", foreground="white", background="red")
        
        # 配置网格权重
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
        main_frame.columnconfigure(0, weight=1)
        main_frame.columnconfigure(1, weight=1)
        main_frame.columnconfigure(2, weight=1)
        button_frame.columnconfigure(0, weight=1)
        button_frame.columnconfigure(1, weight=1)
        button_frame.columnconfigure(2, weight=1)
        
        # 绑定窗口关闭事件
        self.root.protocol("WM_DELETE_WINDOW", self.on_closing)
        
        # 绑定键盘事件
        self.root.bind('<KeyPress>', self.on_key_press)
        self.root.bind('<KeyRelease>', self.on_key_release)
        self.root.focus_set()  # 确保窗口可以接收键盘事件
        
    def update_linear_speed(self, value):
        self.linear_speed = float(value)
        self.update_speed_label()
        
    def update_angular_speed(self, value):
        self.angular_speed = float(value)
        self.update_speed_label()
        
    def update_speed_label(self):
        self.speed_label.config(
            text=f"线速度: {self.linear_speed:.1f} m/s\n角速度: {self.angular_speed:.1f} rad/s"
        )
        
    def move_robot(self, linear, angular):
        if hasattr(self, 'velocity_publisher'):
            self.velocity_publisher.update_velocity(linear, angular)
        
    def stop_robot(self):
        if hasattr(self, 'velocity_publisher'):
            self.velocity_publisher.update_velocity(0.0, 0.0)
        
    def on_key_press(self, event):
        """键盘控制"""
        if event.keysym == 'Up':
            self.move_robot(self.linear_speed, 0.0)
        elif event.keysym == 'Down':
            self.move_robot(-self.linear_speed, 0.0)
        elif event.keysym == 'Left':
            self.move_robot(0.0, self.angular_speed)
        elif event.keysym == 'Right':
            self.move_robot(0.0, -self.angular_speed)
        elif event.keysym == 'space':
            self.stop_robot()
        
    def on_key_release(self, event):
        """释放键盘时停止"""
        if event.keysym in ['Up', 'Down', 'Left', 'Right']:
            self.stop_robot()
        
    def on_closing(self):
        # 停止机器人并关闭 ROS2
        self.stop_robot()
        if hasattr(self, 'velocity_publisher'):
            self.velocity_publisher.destroy_node()
            rclpy.shutdown()
        self.root.destroy()

def main():
    root = tk.Tk()
    app = RobotControlUI(root)
    root.mainloop()

if __name__ == '__main__':
    main()