#!/usr/bin/env python3
"""
静态地图可达性检测模块

该模块提供基于静态地图的路径规划和可达性检测功能，
不考虑动态障碍物，只基于静态地图（.pgm 文件）进行计算。
包含膨胀层处理，确保路径规划时保持与障碍物的安全距离。
"""

import math
import heapq
from typing import List, Tuple, Optional
import numpy as np
from scipy.ndimage import distance_transform_edt


class StaticMapReachabilityChecker:
    """基于静态地图的可达性检测器（包含膨胀层）"""
    
    def __init__(self, robot_radius: float = 0.32, inflation_radius: float = 1.1):
        """
        初始化静态地图检测器
        
        Args:
            robot_radius: 机器人半径（米），默认 0.32m
            inflation_radius: 膨胀半径（米），默认 1.1m
        """
        self.map_data = None
        self.inflated_map = None  # 膨胀后的地图
        self.distance_map = None  # 到最近障碍物的距离（米）
        self.map_info = None
        self.width = 0
        self.height = 0
        self.resolution = 0.05
        self.origin_x = 0.0
        self.origin_y = 0.0
        self.robot_radius = robot_radius
        self.inflation_radius = inflation_radius
        
    def set_map(self, map_data: List[int], map_info: dict):
        """
        设置静态地图数据并进行膨胀处理
        
        Args:
            map_data: 地图数据数组，值为 0-100 表示占用概率，-1 表示未知
            map_info: 地图元信息，包含 width, height, resolution, origin
        """
        self.width = map_info['width']
        self.height = map_info['height']
        self.resolution = map_info['resolution']
        self.origin_x = map_info['origin']['position']['x']
        self.origin_y = map_info['origin']['position']['y']
        
        # 将地图数据转换为 2D numpy 数组
        self.map_data = np.array(map_data, dtype=np.int8).reshape(self.height, self.width)
        
        # 执行膨胀处理
        self._inflate_map()
    
    def _inflate_map(self):
        """
        对静态地图进行膨胀处理
        
        使用距离变换算法，根据机器人半径和膨胀半径计算膨胀后的代价地图。
        膨胀区域内的代价值会根据距离障碍物的远近进行衰减。
        """
        # 创建二值障碍物地图（True = 障碍物）
        # 认为值 >= 50 的单元格是障碍物
        obstacle_map = self.map_data >= 50
        
        # 使用距离变换计算每个自由空间单元格到最近障碍物的距离
        # 注意：distance_transform_edt 计算的是到 False 值的距离
        distance_map = distance_transform_edt(~obstacle_map) * self.resolution
        self.distance_map = distance_map
        
        # 创建膨胀后的地图
        self.inflated_map = np.zeros_like(self.map_data, dtype=np.float32)
        
        # 计算膨胀半径（单元格数）
        inflation_cells = int(self.inflation_radius / self.resolution)
        
        # 对每个单元格计算膨胀代价
        for y in range(self.height):
            for x in range(self.width):
                if self.map_data[y, x] >= 50:
                    # 障碍物单元格，设置为最高代价
                    self.inflated_map[y, x] = 100
                elif self.map_data[y, x] < 0:
                    # 未知区域
                    self.inflated_map[y, x] = -1
                else:
                    # 自由空间，根据距离计算膨胀代价
                    dist = distance_map[y, x]
                    
                    if dist < self.robot_radius:
                        # 在机器人半径内，视为障碍物
                        self.inflated_map[y, x] = 100
                    elif dist < self.inflation_radius:
                        # 在膨胀半径内，使用指数衰减计算代价
                        # 代价从 99 (靠近障碍物) 衰减到 0 (远离障碍物)
                        factor = (self.inflation_radius - dist) / (self.inflation_radius - self.robot_radius)
                        cost = int(99 * math.exp(-1.0 * factor * factor * 2.0))
                        self.inflated_map[y, x] = cost
                    else:
                        # 超出膨胀半径，自由空间
                        self.inflated_map[y, x] = 0

        
    def world_to_map(self, x: float, y: float) -> Tuple[int, int]:
        """将世界坐标转换为地图坐标"""
        mx = int((x - self.origin_x) / self.resolution)
        my = int((y - self.origin_y) / self.resolution)
        return mx, my
    
    def map_to_world(self, mx: int, my: int) -> Tuple[float, float]:
        """将地图坐标转换为世界坐标"""
        x = mx * self.resolution + self.origin_x
        y = my * self.resolution + self.origin_y
        return x, y

    def get_clearance_map(self, mx: int, my: int) -> float:
        """获取指定地图单元格到最近障碍物的距离（米）"""
        if self.distance_map is None:
            return 0.0
        if mx < 0 or mx >= self.width or my < 0 or my >= self.height:
            return 0.0
        return float(self.distance_map[my, mx])

    def get_clearance_world(self, x: float, y: float) -> float:
        """获取世界坐标点到最近障碍物的距离（米）"""
        mx, my = self.world_to_map(x, y)
        return self.get_clearance_map(mx, my)
    
    
    def is_valid_cell(self, mx: int, my: int) -> bool:
        """检查地图单元格是否有效且可通行（考虑膨胀层）"""
        if mx < 0 or mx >= self.width or my < 0 or my >= self.height:
            return False
        
        if self.inflated_map is None:
            # 如果没有膨胀地图，使用原始地图
            cell_value = self.map_data[my, mx]
            return cell_value >= 0 and cell_value < 50
        
        # 使用膨胀后的地图
        # 膨胀值：0 = 自由空间，100 = 障碍物/膨胀区域，-1 = 未知
        # 我们认为值 < 100 的单元格是可通行的（允许在膨胀区域内规划，但会有代价）
        cell_value = self.inflated_map[my, mx]
        return cell_value >= 0 and cell_value < 100
    
    def heuristic(self, a: Tuple[int, int], b: Tuple[int, int]) -> float:
        """A* 启发式函数（欧几里得距离）"""
        return math.sqrt((a[0] - b[0])**2 + (a[1] - b[1])**2)
    
    def get_neighbors(self, pos: Tuple[int, int]) -> List[Tuple[int, int, float]]:
        """
        获取相邻的可通行单元格（考虑膨胀代价）
        
        Returns:
            List of (mx, my, cost) tuples
            cost 包含移动距离和膨胀代价
        """
        mx, my = pos
        neighbors = []
        
        # 8 个方向的邻居
        directions = [
            (1, 0, 1.0),    # 右
            (-1, 0, 1.0),   # 左
            (0, 1, 1.0),    # 上
            (0, -1, 1.0),   # 下
            (1, 1, 1.414),  # 右上
            (1, -1, 1.414), # 右下
            (-1, 1, 1.414), # 左上
            (-1, -1, 1.414) # 左下
        ]
        
        for dx, dy, base_cost in directions:
            nx, ny = mx + dx, my + dy
            if self.is_valid_cell(nx, ny):
                # 计算总代价：基础移动距离 + 膨胀代价
                if self.inflated_map is not None:
                    inflation_cost = self.inflated_map[ny, nx] / 100.0  # 归一化到 0-1
                    # 总代价 = 移动距离 * (1 + 膨胀代价权重)
                    # 这样会优先选择远离障碍物的路径
                    total_cost = base_cost * (1.0 + inflation_cost * 8.0)
                else:
                    total_cost = base_cost
                
                neighbors.append((nx, ny, total_cost))
        
        return neighbors

    
    def find_path(self, start_x: float, start_y: float, 
                  goal_x: float, goal_y: float) -> Optional[List[Tuple[float, float]]]:
        """
        使用 A* 算法在静态地图上寻找路径
        
        Args:
            start_x, start_y: 起点世界坐标
            goal_x, goal_y: 终点世界坐标
            
        Returns:
            路径点列表 [(x, y), ...] 或 None（如果不可达）
        """
        if self.map_data is None:
            raise ValueError("Map data not set. Call set_map() first.")
        
        # 转换为地图坐标
        start_mx, start_my = self.world_to_map(start_x, start_y)
        goal_mx, goal_my = self.world_to_map(goal_x, goal_y)
        
        # 检查起点和终点是否有效
        if not self.is_valid_cell(start_mx, start_my):
            print(f"Start position ({start_x}, {start_y}) -> ({start_mx}, {start_my}) is not valid")
            return None
        
        if not self.is_valid_cell(goal_mx, goal_my):
            print(f"Goal position ({goal_x}, {goal_y}) -> ({goal_mx}, {goal_my}) is not valid")
            return None
        
        # A* 算法
        start = (start_mx, start_my)
        goal = (goal_mx, goal_my)
        
        # 优先队列：(f_score, counter, position)
        counter = 0
        open_set = [(0, counter, start)]
        came_from = {}
        g_score = {start: 0}
        f_score = {start: self.heuristic(start, goal)}
        
        # 用于快速检查节点是否在 open_set 中
        open_set_hash = {start}
        
        while open_set:
            current_f, _, current = heapq.heappop(open_set)
            open_set_hash.discard(current)
            
            # 到达目标
            if current == goal:
                # 重建路径
                path = []
                while current in came_from:
                    x, y = self.map_to_world(current[0], current[1])
                    path.append((x, y))
                    current = came_from[current]
                # 添加起点
                x, y = self.map_to_world(start[0], start[1])
                path.append((x, y))
                path.reverse()
                return path
            
            # 探索邻居
            for neighbor_mx, neighbor_my, move_cost in self.get_neighbors(current):
                neighbor = (neighbor_mx, neighbor_my)
                tentative_g_score = g_score[current] + move_cost
                
                if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    f = tentative_g_score + self.heuristic(neighbor, goal)
                    f_score[neighbor] = f
                    
                    if neighbor not in open_set_hash:
                        counter += 1
                        heapq.heappush(open_set, (f, counter, neighbor))
                        open_set_hash.add(neighbor)
        
        # 没有找到路径
        print(f"No path found from ({start_x}, {start_y}) to ({goal_x}, {goal_y})")
        return None
    
    def is_reachable(self, start_x: float, start_y: float,
                     goal_x: float, goal_y: float) -> bool:
        """
        检查目标点是否可达
        
        Args:
            start_x, start_y: 起点世界坐标
            goal_x, goal_y: 终点世界坐标
            
        Returns:
            True 如果可达，False 否则
        """
        path = self.find_path(start_x, start_y, goal_x, goal_y)
        return path is not None
