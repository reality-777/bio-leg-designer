"""基础几何工具：点、距离、两圆交点、分支选择。

纯 Python 标准库实现，无任何第三方依赖。
对应课程第 9 章「结构基因」中的运动副约束求解——每个圆交点就是一组
「构件长度 + 旋转副」约束的解，两条候选解对应机构的两种装配构型。
"""

from __future__ import annotations

import math
from dataclasses import dataclass


class GeometryError(ValueError):
    """机构在给定参数/角度下无法装配（无实数解或退化）。"""


@dataclass(frozen=True)
class Point:
    x: float
    y: float

    def __add__(self, other: "Point") -> "Point":
        return Point(self.x + other.x, self.y + other.y)

    def __sub__(self, other: "Point") -> "Point":
        return Point(self.x - other.x, self.y - other.y)


def distance(p0: Point, p1: Point) -> float:
    return math.hypot(p1.x - p0.x, p1.y - p0.y)


def circle_intersections(
    c0: Point, r0: float, c1: Point, r1: float, eps: float = 1e-9
) -> tuple[Point, Point]:
    """返回以 c0/c1 为圆心、r0/r1 为半径的两圆交点（至多两个）。

    无解时抛 GeometryError——调用方据此判定该参数组合「不可装配」。
    这是参数化设计器里最重要的合法性闸门：改杆长后整周角度都必须有解。
    """
    if r0 <= 0 or r1 <= 0:
        raise GeometryError("杆长必须为正数")

    dx, dy = c1.x - c0.x, c1.y - c0.y
    d = math.hypot(dx, dy)
    if d < eps:
        raise GeometryError("两圆心重合，姿态无定义")
    if d > r0 + r1 + eps:
        raise GeometryError("两圆相距过远，无交点")
    if d < abs(r0 - r1) - eps:
        raise GeometryError("一圆完全包含另一圆，无交点")

    a = (r0 * r0 - r1 * r1 + d * d) / (2 * d)
    h_sq = r0 * r0 - a * a
    if h_sq < -eps:
        raise GeometryError("无实数交点")
    h = math.sqrt(max(h_sq, 0.0))

    mx = c0.x + (a * dx) / d
    my = c0.y + (a * dy) / d
    ox = (-dy * h) / d
    oy = (dx * h) / d
    return Point(mx + ox, my + oy), Point(mx - ox, my - oy)


def pick(
    candidates: tuple[Point, Point],
    previous: Point | None,
    fallback_key,
) -> Point:
    """从两个候选解中选一个，保证连续运动中机构不「跳构型」。

    有上一帧姿态时选离它更近的解（连续性优先）；
    没有上一帧时（首帧）用 fallback_key 按约定规则选（如取 y 更大者）。
    """
    if previous is not None:
        return min(candidates, key=lambda c: distance(c, previous))
    return min(candidates, key=fallback_key)
