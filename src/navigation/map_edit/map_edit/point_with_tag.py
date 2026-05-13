import os
import json
from datetime import datetime

from PyQt5.QtWidgets import (QApplication, QMainWindow, QLabel, QVBoxLayout, QHBoxLayout, 
                             QWidget, QSlider, QSpinBox, QColorDialog, QPushButton, QFileDialog,
                             QListWidget, QSplitter, QToolBar, QStatusBar, QMessageBox, QLineEdit,
                             QScrollArea, QComboBox)
from PyQt5.QtGui import QPixmap, QImage, QPainter, QColor, QPen, QBrush, QWheelEvent
from PyQt5.QtCore import Qt, QPoint, pyqtSignal, QRectF, QPointF
from geometry_msgs.msg import PointStamped, Point


class PointWithTag:
    def __init__(self, tag="", x=0.0, y=0.0, z=0.0, reachable=True):
        self.tag = tag
        self.point = Point(x=x, y=y, z=z)
        self.reachable = reachable
    
    def to_dict(self):
        return {
            'tag': self.tag,
            'x': self.point.x,
            'y': self.point.y,
            'theta': self.point.z,
            'reachable': self.reachable
        }
    
    @classmethod
    def from_dict(cls, data):
        return cls(
            tag=data.get('tag', ''),
            x=data.get('x', 0.0),
            y=data.get('y', 0.0),
            z=data.get('theta', 0.0),
            reachable=data.get('reachable', True)
        )