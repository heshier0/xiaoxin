from PyQt5.QtWidgets import QLabel
from PyQt5.QtGui import QPainter, QPen, QBrush, QPixmap, QColor, QFont, QPolygonF
from PyQt5.QtCore import Qt, QPoint, QPointF, QRectF, QLineF, pyqtSignal
from PyQt5.QtGui import (QPixmap, QImage, QPainter, QColor, QPen, QBrush, QFont, 
                         QTransform, QPolygonF, QWheelEvent, qRgb)

import math

class MapLabel(QLabel):
    signal_point_moved = pyqtSignal()

    def __init__(self, parent=None):
        """
        初始化地图标签
        :param parent: 父窗口
        """
        super().__init__(parent)
        self.setAlignment(Qt.AlignCenter)
        self.setMinimumSize(400, 300)
        self.original_pixmap = None  # 原始地图（不带点） 从静态图片加载
        self.current_scale = 1.0  # 当前缩放比例
        self.offset = QPoint(0, 0)  # 地图偏移量（用于拖拽）
        self.dragging = False  # 拖拽状态标记
        self.last_pos = QPoint()  # 上一帧鼠标位置
        self.setMouseTracking(True)
        self.setContextMenuPolicy(Qt.NoContextMenu)  # 禁用右键菜单，避免事件拦截
        self.map_resolution = 0.05
        self.map_origin = [0.0, 0.0, 0.0]

        self.robot_pose = None  # 机器人位姿引用 (x, y, theta)
        self.points = None  # 点列表控件引用
        self.laser_scan = [] # 激光雷达点列表
        self.nav_path = [] # 导航路径点列表

        # 右键操作相关状态
        self.right_clicking = False
        self.right_press_map_pos = None  # (map_x, map_y)
        self.preview_theta = 0.0

        # 点位拖拽相关状态
        self.dragging_point = None
        self.is_setting_pose = False

        # 本地 PGM 像素编辑状态；关闭时保留原有的点位与地图拖拽操作。
        self.pgm_edit_mode = False
        self.pgm_tool = 'draw'
        self.pgm_brush_size = 5
        self.pgm_history = []
        self.pgm_history_limit = 20

        
    def set_map_info(self, resolution, origin):
        """设置地图分辨率和原点"""
        self.map_resolution = resolution
        self.map_origin = origin
    
    def set_point_list(self, point_list):
        """设置点列表引用"""
        self.points = point_list
    
    def update_robot_pose(self, pose):
        self.robot_pose = pose
        self.update()
        # self.update() # 被定时器取代

    def update_laser_scan(self, scan_points):
        """更新激光雷达数据
        :param scan_points: list of [x, y] in map frame
        """
        self.laser_scan = scan_points
        # self.update() # 被定时器取代

    def update_nav_path(self, path):
        """更新并绘制路径"""
        self.nav_path = path
        # self.update() # 被定时器取代

    def set_original_pixmap(self, pixmap):
        """设置原始地图（不重置缩放状态）"""
        self.original_pixmap = pixmap
        self.update()  # 触发重绘
        
    def set_right_click_callback(self, callback):
        """设置右键点击回调函数"""
        self.map_right_clicked = callback

    def set_pgm_edit_mode(self, enabled):
        self.pgm_edit_mode = enabled
        self.setCursor(Qt.CrossCursor if enabled else Qt.ArrowCursor)

    def set_pgm_brush(self, tool, size):
        self.pgm_tool = tool
        self.pgm_brush_size = size

    def undo_pgm_edit(self):
        if not self.pgm_history:
            return False
        self.original_pixmap = self.pgm_history.pop()
        self.update()
        return True

    def _save_pgm_history(self):
        if self.original_pixmap:
            self.pgm_history.append(self.original_pixmap.copy())
            del self.pgm_history[:-self.pgm_history_limit]

    def _paint_pgm(self, pos):
        if not self.original_pixmap:
            return
        scaled_width = self.original_pixmap.width() * self.current_scale
        scaled_height = self.original_pixmap.height() * self.current_scale
        map_x = (self.width() - scaled_width) / 2 + self.offset.x()
        map_y = (self.height() - scaled_height) / 2 + self.offset.y()
        image_x = int((pos.x() - map_x) / self.current_scale)
        image_y = int((pos.y() - map_y) / self.current_scale)
        if not (0 <= image_x < self.original_pixmap.width() and
                0 <= image_y < self.original_pixmap.height()):
            return

        color = Qt.black if self.pgm_tool == 'draw' else Qt.white
        radius = self.pgm_brush_size
        painter = QPainter(self.original_pixmap)
        painter.fillRect(image_x - radius, image_y - radius,
                         radius * 2 + 1, radius * 2 + 1, color)
        painter.end()
        self.update()

    def paintEvent(self, event):
        """重绘事件：绘制地图和所有点"""
        if not self.original_pixmap:
            super().paintEvent(event)
            return

        painter = QPainter(self)
        painter.setRenderHint(QPainter.SmoothPixmapTransform)  # 平滑缩放

        # 1. 绘制缩放和偏移后的地图
        scaled_width = self.original_pixmap.width() * self.current_scale
        scaled_height = self.original_pixmap.height() * self.current_scale
        map_x = (self.width() - scaled_width) / 2 + self.offset.x()
        map_y = (self.height() - scaled_height) / 2 + self.offset.y()
        
        painter.drawPixmap(
            QRectF(map_x, map_y, scaled_width, scaled_height),
            self.original_pixmap,
            QRectF(self.original_pixmap.rect())
        )

        # 2. 在地图上绘制所有点
        self._draw_points(painter, map_x, map_y)
        
        # 3. 绘制激光雷达点
        self._draw_laser_scan(painter, map_x, map_y)
        
        # 4. 绘制导航路径
        self._draw_nav_path(painter, map_x, map_y)
        
        # 5. 绘制机器人位姿箭头
        self._draw_robot_pose(painter, map_x, map_y)

        # 6. 绘制右键预览点位 (如果有)
        self._draw_right_click_preview(painter, map_x, map_y)

    def _draw_right_click_preview(self, painter, map_x, map_y):
        """绘制正在右键拖拽时的预览点位"""
        if not self.right_clicking or not self.right_press_map_pos:
            return

        lx, ly = self.right_press_map_pos
        theta = self.preview_theta

        # 将地图坐标转换为原始地图像素坐标
        pix_x = (lx - self.map_origin[0]) / self.map_resolution
        pix_y = self.original_pixmap.height() - (ly - self.map_origin[1]) / self.map_resolution

        # 转换为当前缩放和偏移后的绘制坐标
        draw_x = map_x + pix_x * self.current_scale
        draw_y = map_y + pix_y * self.current_scale

        # 绘制预览样式
        base_size = 8 * self.current_scale
        is_setting_pose = getattr(self, 'is_setting_pose', False)
        
        # 如果是设定初始位姿模式，用蓝色；否则用默认的翡翠绿
        main_color = '#3b82f6' if is_setting_pose else '#10b981'
        
        painter.setOpacity(0.4)
        
        # 增加线宽使其更明显
        pen_width = max(2, int(self.current_scale * 2))
        pen_style = Qt.SolidLine if is_setting_pose else Qt.DashLine
        
        painter.setPen(QPen(QColor(main_color), pen_width, pen_style))
        painter.setBrush(QBrush(QColor(main_color)))
        painter.drawEllipse(QPointF(draw_x, draw_y), base_size, base_size)

        # 绘制预览箭头（加长）
        arrow_length = 3.5 * base_size
        end_x = draw_x + arrow_length * math.cos(theta)
        end_y = draw_y - arrow_length * math.sin(theta)
        
        painter.setOpacity(0.8)
        # 为箭头使用实线
        painter.setPen(QPen(QColor(main_color), pen_width, Qt.SolidLine))
        painter.drawLine(QPointF(draw_x, draw_y), QPointF(end_x, end_y))
        
        # 增加一个小箭头头部
        head_size = base_size * 0.8
        angle = math.pi / 6
        p1 = QPointF(end_x - head_size * math.cos(theta - angle), end_y + head_size * math.sin(theta - angle))
        p2 = QPointF(end_x - head_size * math.cos(theta + angle), end_y + head_size * math.sin(theta + angle))
        painter.drawPolyline(QPolygonF([p1, QPointF(end_x, end_y), p2]))


    def _draw_laser_scan(self, painter, map_x, map_y):
        """绘制激光雷达点"""
        if not hasattr(self, 'laser_scan') or not self.laser_scan:
            return
            
        painter.setPen(Qt.NoPen)
        painter.setBrush(QColor(255, 0, 0, 100)) # 半透明红色

        point_size = max(2, int(3 * self.current_scale))
        
        for lx, ly in self.laser_scan:
            # 将地图坐标转换为原始地图像素坐标
            pix_x = (lx - self.map_origin[0]) / self.map_resolution
            pix_y = self.original_pixmap.height() - (ly - self.map_origin[1]) / self.map_resolution
            
            # 转换为当前缩放和偏移后的绘制坐标
            draw_x = map_x + pix_x * self.current_scale
            draw_y = map_y + pix_y * self.current_scale
            
            painter.drawEllipse(QPointF(draw_x, draw_y), point_size/2, point_size/2)

    def _draw_nav_path(self, painter, map_x, map_y):
        """绘制导航路径"""
        if not hasattr(self, 'nav_path') or not self.nav_path:
            return
            
        painter.setPen(QPen(QColor(0, 0, 255, 150), max(2, int(2 * self.current_scale)), Qt.SolidLine))
        
        last_pt = None
        for pt in self.nav_path:
            lx, ly = pt['x'], pt['y']
            # 将地图坐标转换为原始地图像素坐标
            pix_x = (lx - self.map_origin[0]) / self.map_resolution
            pix_y = self.original_pixmap.height() - (ly - self.map_origin[1]) / self.map_resolution
            
            # 转换为当前缩放和偏移后的绘制坐标
            draw_x = map_x + pix_x * self.current_scale
            draw_y = map_y + pix_y * self.current_scale
            
            curr_pt = QPointF(draw_x, draw_y)
            if last_pt:
                painter.drawLine(last_pt, curr_pt)
            last_pt = curr_pt

    def _draw_points(self, painter, map_x, map_y):
        """在当前缩放状态下绘制所有点"""
        if not self.points:
            return

        # 遍历所有点并绘制
        for point in self.points:
            # 将地图坐标转换为原始地图像素坐标
            pix_x = (point.point.x - self.map_origin[0]) / self.map_resolution
            pix_y = self.original_pixmap.height() - (point.point.y - self.map_origin[1]) / self.map_resolution

            # 转换为当前缩放和偏移后的绘制坐标
            draw_x = map_x + pix_x * self.current_scale
            draw_y = map_y + pix_y * self.current_scale

            # 基础尺寸（与机器人保持一致）
            base_size = 8 * self.current_scale  # 点的圆半径
            point_line_width = max(1, int(self.current_scale * 1.5))
            
            # 根据是否可达选择颜色 (使用更专业的配色)
            is_reachable = getattr(point, 'reachable', True)
            if is_reachable:
                # 翡翠绿 (Emerald Green)
                main_color = '#10b981' 
                border_color = '#059669'
                text_color = '#10b981' # 调亮文字颜色
            else:
                # 灰蓝色 (Slate Gray)
                main_color = '#94a3b8'
                border_color = '#64748b'
                text_color = '#94a3b8' # 调亮文字颜色
            
            # ===== 绘制点的颜色圆 =====
            painter.setPen(QPen(QColor(border_color), point_line_width))
            painter.setBrush(QBrush(QColor(main_color)))
            painter.setOpacity(0.4)
            painter.drawEllipse(QPointF(draw_x, draw_y), base_size, base_size)
            
            # ===== 绘制点的方向指示线 =====
            theta = point.point.z  # z值存储的是theta（角度）
            painter.setOpacity(0.6)
            painter.setPen(QPen(QColor(border_color), point_line_width))
            
            # 箭头参数
            arrow_length = 1.8 * base_size  # 箭头长度
            arrow_head_size = 0.5 * base_size  # 箭头头部大小
            
            # 从圆心开始的方向线
            start_x = draw_x
            start_y = draw_y
            
            # 计算终点
            end_x = draw_x + arrow_length * math.cos(theta)
            end_y = draw_y - arrow_length * math.sin(theta)
            
            # 绘制方向线
            painter.drawLine(QPointF(start_x, start_y), QPointF(end_x, end_y))
            
            # ===== 绘制箭头头部 =====
            painter.setBrush(QBrush(QColor(main_color)))
            painter.setPen(QPen(QColor(border_color), point_line_width))
            painter.setOpacity(0.5)
            
            arrow_angle = math.pi / 6  # 30度
            
            # 箭头头部左边点
            left_x = end_x - arrow_head_size * math.cos(theta - arrow_angle)
            left_y = end_y + arrow_head_size * math.sin(theta - arrow_angle)
            
            # 箭头头部右边点
            right_x = end_x - arrow_head_size * math.cos(theta + arrow_angle)
            right_y = end_y + arrow_head_size * math.sin(theta + arrow_angle)
            
            # 绘制箭头头部三角形
            arrow_points = QPolygonF([
                QPointF(end_x, end_y),
                QPointF(left_x, left_y),
                QPointF(right_x, right_y)
            ])
            painter.drawPolygon(arrow_points)
            
            # ===== 绘制点的tag标签 =====
            painter.setOpacity(1.0) # 文字恢复不透明
            font = QFont("Inter UI", 10)
            if not font.exactMatch():
                font = QFont("Segoe UI", 10)
            
            font.setBold(is_reachable)
            if not is_reachable:
                font.setItalic(True)
            painter.setFont(font)
            
            # 标签位置在点的上方
            label_x = draw_x + base_size 
            label_y = draw_y - base_size
            display_text = point.tag if is_reachable else f"{point.tag}[不可达]"
            
            # 绘制阴影/描边增强对比度（在黑色背景下非常有帮助）
            painter.setPen(QPen(QColor(0, 0, 0, 200) if is_reachable else QColor(255, 255, 255, 200))) 
            # 如果是明亮文字用黑边，如果是深色文字用白边。这里我们强制使用柔和的对比层
            # 绘制一个简单的4方向白色描边/光晕
            painter.setPen(QPen(QColor(255, 255, 255, 180)))
            for dx, dy in [(-1, -1), (-1, 1), (1, -1), (1, 1)]:
                painter.drawText(int(label_x) + dx, int(label_y) + dy, display_text)

            painter.setPen(QPen(QColor(text_color)))
            painter.drawText(int(label_x), int(label_y), display_text)

    def _draw_robot_pose(self, painter, map_x, map_y):
        """绘制机器人位姿箭头"""
        if self.robot_pose is None:
            return
        
        try:
            x, y, theta = self.robot_pose
            
            # 将地图坐标转换为原始地图像素坐标
            pix_x = (x - self.map_origin[0]) / self.map_resolution
            pix_y = self.original_pixmap.height() - (y - self.map_origin[1]) / self.map_resolution
            
            # 转换为当前缩放和偏移后的绘制坐标
            draw_x = map_x + pix_x * self.current_scale
            draw_y = map_y + pix_y * self.current_scale
            
            # 基础尺寸设置（所有尺寸都基于这个）
            base_size = 8 * self.current_scale  # 基础圆半径
            arrow_length = 2.5 * base_size      # 箭头长度是圆半径的2.5倍
            arrow_head_size = 0.8 * base_size   # 箭头头部大小是圆半径的0.8倍
            line_width = max(1, int(self.current_scale * 2))  # 线宽随缩放变化
            
            # ===== 绘制机器人圆形（背景圆） =====
            painter.setOpacity(0.3)
            # 使用更具科技感的电光蓝 (Electric Blue) 以区分绿色的点位
            painter.setPen(QPen(QColor('#3b82f6'), line_width))
            painter.setBrush(QBrush(QColor('#3b82f6')))
            painter.drawEllipse(QPointF(draw_x, draw_y), base_size, base_size)
            
            # ===== 绘制方向指示线 =====
            painter.setOpacity(1.0)
            painter.setPen(QPen(QColor('#2563eb'), line_width))
            
            # 从圆心开始的起点
            start_x = draw_x
            start_y = draw_y
            
            # 计算终点
            end_x = draw_x + arrow_length * math.cos(theta)
            end_y = draw_y - arrow_length * math.sin(theta)
            
            # 绘制主轴线（从圆心开始）
            painter.drawLine(QPointF(start_x, start_y), QPointF(end_x, end_y))
            
            # ===== 绘制箭头头部（三角形） =====
            painter.setBrush(QBrush(QColor('#3b82f6')))
            painter.setPen(QPen(QColor('#2563eb'), line_width))
            painter.setOpacity(0.8)
            
            arrow_angle = math.pi / 6  # 30度
            
            # 箭头头部左边点
            left_x = end_x - arrow_head_size * math.cos(theta - arrow_angle)
            left_y = end_y + arrow_head_size * math.sin(theta - arrow_angle)
            
            # 箭头头部右边点
            right_x = end_x - arrow_head_size * math.cos(theta + arrow_angle)
            right_y = end_y + arrow_head_size * math.sin(theta + arrow_angle)
            
            # 绘制箭头头部三角形
            points = QPolygonF([
                QPointF(end_x, end_y),
                QPointF(left_x, left_y),
                QPointF(right_x, right_y)
            ])
            painter.drawPolygon(points)
            
        except Exception as e:
            # 绘制失败时静默处理
            pass

    def wheelEvent(self, event):
        """鼠标滚轮事件：缩放地图"""
        if not self.original_pixmap:
            return

        # 缩放因子（1.2倍）
        zoom_factor = 1.2
        if event.angleDelta().y() > 0:
            # 上滚：放大
            self.current_scale = min(self.current_scale * zoom_factor, 5.0)  # 最大5倍
        else:
            # 下滚：缩小
            self.current_scale = max(self.current_scale / zoom_factor, 0.1)  # 最小0.1倍

        self.update()  # 重绘

    def update_OccupancyGrid(self, map_data, map_info):
        """更新地图数据，兼容对象和字典格式"""
        if map_data is not None and map_info is not None:
            # print(f"DEBUG: update_OccupancyGrid map_info type: {type(map_info)}")
            # print(f"DEBUG: map_info content keys: {map_info.keys() if isinstance(map_info, dict) else 'not a dict'}")
            
            # 兼容 roslibpy (dict) 和 rclpy (object)
            def get_attr(obj, attr, default=None):
                if isinstance(obj, dict):
                    return obj.get(attr, default)
                try:
                    return getattr(obj, attr, default)
                except AttributeError:
                    return default

            # 更新地图参数
            self.map_resolution = get_attr(map_info, 'resolution', 0.05)
            origin = get_attr(map_info, 'origin')
            if origin:
                pos = get_attr(origin, 'position')
                if pos:
                    self.map_origin = [
                        get_attr(pos, 'x', 0.0),
                        get_attr(pos, 'y', 0.0),
                        get_attr(pos, 'z', 0.0)
                    ]
            
            # 将OccupancyGrid数据转换为图像
            width = get_attr(map_info, 'width', 0)
            height = get_attr(map_info, 'height', 0)
            
            # 创建QImage
            image = QImage(width, height, QImage.Format_Grayscale8)
            
            # 填充像素
            for y_ros in range(height):
                # 图像的最顶行 (y_img=0) 对应 ROS 数据的最底行 (y_ros=height-1)
                y_img = height - 1 - y_ros
                for x in range(width):
                    idx = y_ros * width + x
                    value = map_data[idx]
                    
                    if value == -1:  # 未知区域
                        gray = 128
                    elif value == 0:  # 空闲区域
                        gray = 255
                    else:  # 障碍物
                        gray = 255*(100 - value)//100
                    
                    # 使用QColor设置像素
                    image.setPixel(x, y_img, QColor(gray, gray, gray).rgb())
            self.original_pixmap = QPixmap.fromImage(image)
            self.update()

    def _find_point_at(self, pos):
        """检查指定屏幕坐标处是否存在点位，返回点位对象"""
        if not self.original_pixmap or not self.points:
            return None

        scaled_width = self.original_pixmap.width() * self.current_scale
        scaled_height = self.original_pixmap.height() * self.current_scale
        map_draw_x = (self.width() - scaled_width) / 2 + self.offset.x()
        map_draw_y = (self.height() - scaled_height) / 2 + self.offset.y()

        for point in self.points:
            # 计算点的屏幕位置
            pix_x = (point.point.x - self.map_origin[0]) / self.map_resolution
            pix_y = self.original_pixmap.height() - (point.point.y - self.map_origin[1]) / self.map_resolution
            
            draw_x = map_draw_x + pix_x * self.current_scale
            draw_y = map_draw_y + pix_y * self.current_scale
            
            # 检查距离 (半径 15 像素内)
            dist = math.sqrt((pos.x() - draw_x)**2 + (pos.y() - draw_y)**2)
            if dist < 15:
                return point
        return None

    def mousePressEvent(self, event):

        """鼠标按下事件：左键开始拖拽，右键生成点"""
        if not self.original_pixmap:
            super().mousePressEvent(event)
            return

        if self.pgm_edit_mode:
            if event.button() == Qt.LeftButton:
                self._save_pgm_history()
                self._paint_pgm(event.pos())
            elif event.button() == Qt.RightButton:
                self.dragging = True
                self.last_pos = event.pos()
                self.setCursor(Qt.ClosedHandCursor)
            event.accept()
            return

        if event.button() == Qt.LeftButton:
            # 1. 检查是否点击了某个现有的点
            clicked_point = self._find_point_at(event.pos())
            
            if clicked_point:
                # 命中：开始拖拽点
                self.dragging_point = clicked_point
                self.setCursor(Qt.SizeAllCursor)
            else:
                # 未命中点：开始拖拽整个地图
                self.dragging = True
                self.last_pos = event.pos()
                self.setCursor(Qt.ClosedHandCursor)
            
            event.accept()


        elif event.button() == Qt.RightButton:
            # 右键：记录初步位置，标记正在选择方向
            label_pos = event.pos()
            scaled_width = self.original_pixmap.width() * self.current_scale
            scaled_height = self.original_pixmap.height() * self.current_scale
            start_x = (self.width() - scaled_width) / 2 + self.offset.x()
            start_y = (self.height() - scaled_height) / 2 + self.offset.y()
        
            scaled_x = label_pos.x() - start_x
            scaled_y = label_pos.y() - start_y
            
            pix_x = scaled_x / self.current_scale
            pix_y = scaled_y / self.current_scale
        
            if 0 <= pix_x < self.original_pixmap.width() and 0 <= pix_y < self.original_pixmap.height():
                self.right_press_map_pos = (
                    self.map_origin[0] + pix_x * self.map_resolution,
                    self.map_origin[1] + (self.original_pixmap.height() - pix_y) * self.map_resolution
                )
                self.right_clicking = True
                self.preview_theta = 0.0
                self.update()
            event.accept()

    def mouseMoveEvent(self, event):
        """鼠标移动事件：处理拖拽地图、点位或指定右键点位方向"""
        if self.pgm_edit_mode:
            if event.buttons() & Qt.LeftButton:
                self._paint_pgm(event.pos())
            elif self.dragging and event.buttons() & Qt.RightButton:
                delta = event.pos() - self.last_pos
                self.offset += delta
                self.last_pos = event.pos()
                self.update()
            event.accept()
            return

        if self.dragging and self.original_pixmap:
            # 计算移动增量并更新偏移
            delta = event.pos() - self.last_pos
            self.offset += delta
            self.last_pos = event.pos()
            self.update()  # 重绘
        elif self.dragging_point and self.original_pixmap:
            # 拖拽现有点位
            label_pos = event.pos()
            scaled_width = self.original_pixmap.width() * self.current_scale
            scaled_height = self.original_pixmap.height() * self.current_scale
            start_x = (self.width() - scaled_width) / 2 + self.offset.x()
            start_y = (self.height() - scaled_height) / 2 + self.offset.y()
            
            scaled_x = label_pos.x() - start_x
            scaled_y = label_pos.y() - start_y
            
            pix_x = scaled_x / self.current_scale
            pix_y = scaled_y / self.current_scale
            
            # 更新点位坐标 (限制在地图范围内)
            if 0 <= pix_x < self.original_pixmap.width() and 0 <= pix_y < self.original_pixmap.height():
                self.dragging_point.point.x = self.map_origin[0] + pix_x * self.map_resolution
                self.dragging_point.point.y = self.map_origin[1] + (self.original_pixmap.height() - pix_y) * self.map_resolution
                # 移动以后，重置可达状态
                self.dragging_point.reachable = True
                self.update()
                
        elif self.right_clicking and self.right_press_map_pos:

            # 更新预览角度
            label_pos = event.pos()
            
            # 计算在地图视图中的像素中心坐标
            lx, ly = self.right_press_map_pos
            pix_x = (lx - self.map_origin[0]) / self.map_resolution
            pix_y = self.original_pixmap.height() - (ly - self.map_origin[1]) / self.map_resolution
            
            scaled_width = self.original_pixmap.width() * self.current_scale
            scaled_height = self.original_pixmap.height() * self.current_scale
            map_draw_x = (self.width() - scaled_width) / 2 + self.offset.x()
            map_draw_y = (self.height() - scaled_height) / 2 + self.offset.y()
            
            center_x = map_draw_x + pix_x * self.current_scale
            center_y = map_draw_y + pix_y * self.current_scale
            
            # 计算 delta
            dx = label_pos.x() - center_x
            dy = center_y - label_pos.y() # Qt 坐标 y 是向下的
            
            # 使用 math.atan2 获取角度
            self.preview_theta = math.atan2(dy, dx)
            self.update()
        else:
            # 非拖拽状态：检查鼠标是否悬停在点位上，改变指针形状
            if self._find_point_at(event.pos()):
                self.setCursor(Qt.SizeAllCursor)
            else:
                self.setCursor(Qt.ArrowCursor)

            
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event):
        """鼠标释放事件：结束拖拽或确认右键点位"""
        if self.pgm_edit_mode:
            if event.button() == Qt.RightButton:
                self.dragging = False
                self.setCursor(Qt.CrossCursor)
            event.accept()
            return

        if event.button() == Qt.LeftButton:
            if self.dragging:
                self.dragging = False
            if self.dragging_point:
                self.dragging_point = None
                # 通知编辑器刷新列表内容 (因为点的坐标变了)
                self.signal_point_moved.emit()
                self.update()
            self.setCursor(Qt.ArrowCursor)

        elif event.button() == Qt.RightButton:
            if self.right_clicking and self.right_press_map_pos:
                mx, my = self.right_press_map_pos
                theta = self.preview_theta
                
                # 回调 (map_x, map_y, theta)
                if hasattr(self, 'map_right_clicked') and callable(self.map_right_clicked):
                    # 为了兼容性，我们可以先检查回调支持的参数个数，或者直接修改编辑器
                    try:
                        self.map_right_clicked(mx, my, theta)
                    except TypeError:
                        self.map_right_clicked(mx, my) # 降级方案
                
                self.right_clicking = False
                self.right_press_map_pos = None
                self.update()
                
        # 安全措施：无论什么按钮，如果正在拖动都重置状态
        elif self.dragging:
            self.dragging = False
            self.setCursor(Qt.ArrowCursor)
        super().mouseReleaseEvent(event)
    
    def leaveEvent(self, event):
        """鼠标离开控件时重置拖动状态"""
        if self.dragging:
            self.dragging = False
            self.setCursor(Qt.ArrowCursor)
        super().leaveEvent(event)

    def resizeEvent(self, event):
        """窗口大小变化时重绘"""
        self.update()
        super().resizeEvent(event)
