import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import numpy as np
import message_filters

class CameraSubscriber(Node):
    def __init__(self):
        super().__init__('camera_subscriber_111')
        self.bridge = CvBridge()
        
        # 定义话题名称
        color_topic = '/camera_upper/camera_upper/color/image_raw'
        # 建议使用对齐后的深度图话题，方便深度与像素对应
        depth_topic = '/camera_upper/camera_upper/aligned_depth_to_color/image_raw'
        
        self.get_logger().info(f'正在订阅话题: \n  Color: {color_topic}\n  Depth: {depth_topic}')

        # 创建订阅者
        self.color_sub = message_filters.Subscriber(self, Image, color_topic)
        self.depth_sub = message_filters.Subscriber(self, Image, depth_topic)

        # 时间同步 (ApproximateTimeSynchronizer 允许时间戳有细微差异)
        # queue_size: 队列大小
        # slop: 允许的时间差（秒），0.1秒通常足够
        self.ts = message_filters.ApproximateTimeSynchronizer(
            [self.color_sub, self.depth_sub], 
            queue_size=10, 
            slop=0.1
        )
        self.ts.registerCallback(self.image_callback)

    def image_callback(self, color_msg, depth_msg):
        try:
            # 1. 转换彩色图 (sensor_msgs/Image -> OpenCV BGR8)
            color_image = self.bridge.imgmsg_to_cv2(color_msg, desired_encoding='bgr8')
            
            # 2. 转换深度图 (sensor_msgs/Image -> OpenCV 16UC1)
            # Realsense 的原始深度图通常是 16位无符号整数，单位是毫米(mm)
            depth_image = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='16UC1')
            
            # 3. 数据处理示例 (例如提取图像中心点的深度)
            h, w = depth_image.shape
            center_depth_mm = depth_image[h // 2, w // 2]
            center_depth_m = center_depth_mm * 0.001  # 毫米转米
            
            # 打印调试信息 (频率控制，避免刷屏)
            if np.random.rand() < 0.05:  # 约5%的概率打印
                self.get_logger().info(f'图像接收成功! 中心点深度: {center_depth_m:.2f} 米')

            # 4. 可视化 (如果在具有图形界面的环境运行)
            # 为了方便查看，我们将深度图映射到 0-255 的伪彩色图
            depth_colormap = cv2.applyColorMap(
                cv2.convertScaleAbs(depth_image, alpha=0.03), 
                cv2.COLORMAP_JET
            )
            
            # 拼接并显示
            combined = np.hstack((color_image, depth_colormap))
            cv2.imshow('Camera Upper - Color & Depth (Aligned)', combined)
            cv2.waitKey(1)

        except Exception as e:
            self.get_logger().error(f'处理图像时出错: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = CameraSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('节点正在退出...')
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
