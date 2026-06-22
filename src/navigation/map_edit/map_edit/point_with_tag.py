"""工位点位数据结构（无 ROS / geometry_msgs 依赖）。"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class Point3:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


class PointWithTag:
    def __init__(self, tag: str = "", x: float = 0.0, y: float = 0.0, z: float = 0.0, reachable: bool = True):
        self.tag = tag
        self.point = Point3(x=x, y=y, z=z)
        self.reachable = reachable

    def to_dict(self):
        return {
            "tag": self.tag,
            "x": self.point.x,
            "y": self.point.y,
            "theta": self.point.z,
            "reachable": self.reachable,
        }

    @classmethod
    def from_dict(cls, data):
        return cls(
            tag=data.get("tag", ""),
            x=data.get("x", 0.0),
            y=data.get("y", 0.0),
            z=data.get("theta", 0.0),
            reachable=data.get("reachable", True),
        )
