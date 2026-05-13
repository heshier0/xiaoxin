import pyrealsense2 as rs
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

# 相机序列号
SERIAL_2 = "243722073472"

class FallPreventionNode(Node):
    def __init__(self):
        super().__init__('fall_prevention_node', parameter_overrides=[])
        
        # 参数可通过 launch 文件或命令行动态调参
        self.declare_parameter('safe_distance', 0.65)           # 米
        self.declare_parameter('detection_region_ratio', 0.35)  # 下部35%
        self.declare_parameter('valid_ratio_threshold', 0.08)
        
        self.safe_distance = self.get_parameter('safe_distance').value
        self.region_ratio = self.get_parameter('detection_region_ratio').value
        self.valid_th = self.get_parameter('valid_ratio_threshold').value

        # 只发布一个 Bool 话题
        self.safety_pub = self.create_publisher(Bool, '/ladder_safety', 10)
        
        # Realsense 初始化
        self.pipeline = rs.pipeline()
        config = rs.config()
        config.enable_device(SERIAL_2)
        config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 15)
        config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 15)
        
        self.profile = self.pipeline.start(config)
        self.align = rs.align(rs.stream.color)
        
        depth_sensor = self.profile.get_device().first_depth_sensor()
        self.depth_scale = depth_sensor.get_depth_scale()
        
        self.get_logger().info("Fall Prevention Node 已启动 → 发布 /ladder_safety (Bool)")  # true 表示需要停, false表示安全

        # 30Hz 检测
        self.timer = self.create_timer(1/15.0, self.detection_loop)
    def detection_loop(self):
        msg = Bool()
        msg.data = True
        try:
            frames = self.pipeline.wait_for_frames()
            aligned = self.align.process(frames)
            depth_frame = aligned.get_depth_frame()
            if not depth_frame:
                self.safety_pub.publish(msg)
                return

            # 获取深度比例尺
            depth_sensor = self.pipeline.get_active_profile().get_device().first_depth_sensor()
            depth_scale = depth_sensor.get_depth_scale()
            
            # 分析深度信息
            region_stats = self.get_depth_region_stats(depth_frame, depth_scale)
            
            # 评估安全性
            stop_regions = self.assess_safety(region_stats)
            if not stop_regions: 
                msg.data = False   # 安全
            else:
                for region in stop_regions:
                    self.get_logger().warn("Fall Risk Detected in " + region + region_stats[region].__str__())
        except Exception as e:
            self.get_logger().error(f"Detection error: {e}")
        
        self.safety_pub.publish(msg)

    def destroy_node(self):
        self.pipeline.stop()
        super().destroy_node()
        
    def get_depth_region_stats(self, depth_frame, depth_scale):
        """分析深度图像中不同区域的深度统计信息"""
        depth_image = np.asanyarray(depth_frame.get_data())
        height, width = depth_image.shape
        
        # 定义检测区域（图像下部）
        region_height = int(height * self.detection_region_ratio)
        start_row = height - region_height
        
        # 将检测区域分为左、中、右三个子区域
        region_width = width // 3
        regions = {
            'left': (start_row, height, 0, region_width),
            'center': (start_row, height, region_width, 2 * region_width),
            'right': (start_row, height, 2 * region_width, width)
        }
        
        region_stats = {}
        
        for region_name, (row_start, row_end, col_start, col_end) in regions.items():
            region_depth = depth_image[row_start:row_end, col_start:col_end]
            
            # 转换为米并过滤无效值
            region_depth_meters = region_depth.astype(float) * depth_scale
            valid_depths = region_depth_meters[(region_depth_meters > self.min_valid_depth) & 
                                             (region_depth_meters < 10)]  # 过滤过远的值
            
            if len(valid_depths) > 0:
                max_depth = np.max(valid_depths)
                mean_depth = np.mean(valid_depths)
                valid_pixels_ratio = len(valid_depths) / region_depth.size
            else:
                max_depth = float('inf')
                mean_depth = float('inf')
                valid_pixels_ratio = 0
                
            region_stats[region_name] = {
                'max_depth': max_depth,
                'mean_depth': mean_depth,
                'valid_ratio': valid_pixels_ratio
            }
            
        return region_stats
    
    def assess_safety(self, region_stats):
        """评估各区域的安全性"""
        stop_regions = []
        
        for region_name, stats in region_stats.items():
            if stats['valid_ratio'] < 0.1:  # 有效数据太少
                stop_regions.append(region_name)
                continue
                
            if stats['mean_depth'] > self.safe_distance:
                stop_regions.append(region_name)
                
        return stop_regions


def main():
    rclpy.init(args=args)
    node = FallPreventionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
