"""腿型定义与姿态求解。

一种腿型 = 一组杆长参数 + 一套关节拓扑 + 一个求解函数。
新增腿型（如 Klann、Chebyshev）只需新增一个 LinkageSpec，
前端的「换模块」下拉框会自动列出所有已注册腿型。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable

from .geometry import GeometryError, Point, circle_intersections, pick

Pose = dict[str, Point]


@dataclass
class LinkageSpec:
    key: str
    name: str
    description: str
    order: tuple[str, ...]
    defaults: dict[str, float]
    ranges: dict[str, tuple[float, float]]
    joint_labels: dict[str, str]
    segments: dict[str, tuple[str, str]]
    solve: Callable[[dict[str, float], float, Pose | None], Pose] = field(repr=False)


# ---------- Jansen 腿（Theo Jansen "holy numbers"，Strandbeest 经典腿型） ----------

JANSEN_ORDER = ("a", "b", "c", "d", "e", "f", "g", "h", "i", "j", "k", "l", "m")
JANSEN_DEFAULTS = {
    "a": 38.0, "b": 41.5, "c": 39.3, "d": 40.1, "e": 55.8, "f": 39.4,
    "g": 36.7, "h": 65.7, "i": 49.0, "j": 50.0, "k": 61.9, "l": 7.8, "m": 15.0,
}
JANSEN_RANGES = {
    "a": (10.0, 90.0), "b": (15.0, 110.0), "c": (15.0, 110.0),
    "d": (15.0, 110.0), "e": (20.0, 130.0), "f": (15.0, 110.0),
    "g": (15.0, 110.0), "h": (20.0, 150.0), "i": (20.0, 120.0),
    "j": (20.0, 120.0), "k": (20.0, 140.0), "l": (0.0, 40.0),
    "m": (5.0, 45.0),
}
JANSEN_JOINTS = {
    "ground": "O2", "crankCenter": "O4", "crankEnd": "X",
    "upperJoint": "W", "lowerJoint": "U", "leftJoint": "V",
    "kneeJoint": "T", "foot": "S",
}
JANSEN_SEGMENTS = {
    "b": ("ground", "upperJoint"), "c": ("ground", "lowerJoint"),
    "d": ("ground", "leftJoint"), "e": ("leftJoint", "upperJoint"),
    "f": ("leftJoint", "kneeJoint"), "g": ("lowerJoint", "kneeJoint"),
    "h": ("kneeJoint", "foot"), "i": ("lowerJoint", "foot"),
    "j": ("crankEnd", "upperJoint"), "k": ("crankEnd", "lowerJoint"),
    "m": ("crankCenter", "crankEnd"),
}


def solve_jansen(p: dict[str, float], angle_deg: float, previous: Pose | None = None) -> Pose:
    """按给定曲柄角求 Jansen 腿全部关节位置。

    5 次圆交点依次解出 W/U/V/T/S。有 previous 时取连续分支，
    避免曲柄转过某些角度时机构突然翻转（这是初学者最容易踩的坑）。
    """
    ground = Point(0.0, 0.0)
    crank_center = Point(p["a"], p["l"])
    rad = math.radians(angle_deg)
    crank_end = Point(
        crank_center.x + p["m"] * math.cos(rad),
        crank_center.y + p["m"] * math.sin(rad),
    )

    upper = pick(
        circle_intersections(ground, p["b"], crank_end, p["j"]),
        previous["upperJoint"] if previous else None,
        lambda c: -c.y,
    )
    lower = pick(
        circle_intersections(ground, p["c"], crank_end, p["k"]),
        previous["lowerJoint"] if previous else None,
        lambda c: c.y,
    )
    left = pick(
        circle_intersections(ground, p["d"], upper, p["e"]),
        previous["leftJoint"] if previous else None,
        lambda c: c.x,
    )
    knee = pick(
        circle_intersections(left, p["f"], lower, p["g"]),
        previous["kneeJoint"] if previous else None,
        lambda c: c.x,
    )
    foot = pick(
        circle_intersections(knee, p["h"], lower, p["i"]),
        previous["foot"] if previous else None,
        lambda c: c.y,
    )
    return {
        "ground": ground, "crankCenter": crank_center, "crankEnd": crank_end,
        "upperJoint": upper, "lowerJoint": lower, "leftJoint": left,
        "kneeJoint": knee, "foot": foot,
    }


JANSEN = LinkageSpec(
    key="jansen",
    name="Jansen 腿（Jansen's Linkage）",
    description="Theo Jansen 海滩步行兽的经典腿型，13 个杆长参数，足端走出带平底段的闭合轨迹。",
    order=JANSEN_ORDER,
    defaults=dict(JANSEN_DEFAULTS),
    ranges={k: tuple(v) for k, v in JANSEN_RANGES.items()},
    joint_labels=dict(JANSEN_JOINTS),
    segments={k: tuple(v) for k, v in JANSEN_SEGMENTS.items()},
    solve=solve_jansen,
)


# 预设腿型：同一拓扑、不同杆长组合 → 不同运动特性。
# 这是「更换零部件/模块」的数据层：前端下拉框与这里共享同一份定义。
PRESETS: dict[str, dict] = {
    "standard": {
        "name": "标准 Jansen 腿",
        "desc": "holy numbers 原始值，平底段最经典",
        "params": dict(JANSEN_DEFAULTS),
    },
    "longstride": {
        "name": "长步幅腿",
        "desc": "加长 h/i 小腿，步幅 73.8（+10%），平底仍平稳",
        "params": {**JANSEN_DEFAULTS, "h": 70.0, "i": 60.0, "f": 44.0, "g": 38.0},
    },
    "highstep": {
        "name": "高越障腿",
        "desc": "抬高曲柄轴、缩短曲柄，抬腿高度 +27%",
        "params": {**JANSEN_DEFAULTS, "a": 36.0, "m": 13.0, "l": 6.0},
    },
}

REGISTRY: dict[str, LinkageSpec] = {JANSEN.key: JANSEN}


def register(spec: LinkageSpec) -> None:
    """注册新腿型——成员 1 第 2 天扩展 Klann/Chebyshev 时只需调用此函数。"""
    REGISTRY[spec.key] = spec


def get(key: str) -> LinkageSpec:
    if key not in REGISTRY:
        raise KeyError(f"未注册腿型 {key!r}，可选：{list(REGISTRY)}")
    return REGISTRY[key]


def trace(spec: LinkageSpec, params: dict[str, float], samples: int = 360) -> dict:
    """扫过一整周曲柄角，返回足端轨迹、每帧姿态与合法性诊断。

    若某个角度无实数解，记录失败角度并跳过，而不是让整个程序崩溃——
    改杆长参数时经常出现局部不可装配，这是参数化设计器要如实报告的。
    """
    points: list[Point] = []
    poses: list[Pose] = []
    failures: list[dict] = []
    previous: Pose | None = None
    for i in range(samples):
        angle = 360.0 * i / samples
        try:
            pose = spec.solve(params, angle, previous)
        except GeometryError as exc:
            failures.append({"angle": round(angle, 2), "reason": str(exc)})
            continue
        previous = pose
        poses.append(pose)
        points.append(pose["foot"])
    return {
        "points": points,
        "poses": poses,
        "angles": [360.0 * i / samples for i in range(samples)],
        "failures": failures,
        "valid": len(failures) == 0 and len(points) == samples,
    }
