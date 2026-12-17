"""仿生步行机构参数化设计器 · 运动学核心。

纯 Python 标准库实现，零第三方依赖。
"""

from .geometry import GeometryError, Point, circle_intersections, distance
from .linkages import JANSEN, PRESETS, REGISTRY, LinkageSpec, get, register, trace
from .metrics import evaluate, evaluate_trace, score

__all__ = [
    "GeometryError", "Point", "circle_intersections", "distance",
    "JANSEN", "PRESETS", "REGISTRY", "LinkageSpec", "get", "register", "trace",
    "evaluate", "evaluate_trace", "score",
]
