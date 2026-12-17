"""轨迹评价指标：把「这条腿走得好不好」变成可比较的数字。

三个指标对应课程第 13 章「可信度」中可量化的那一部分：
步幅（能走多远）、平底度（接地是否平稳）、抬腿高度（能否越障）。
全部从足端轨迹直接计算，无需任何仿真软件。
"""

from __future__ import annotations

from .geometry import Point, distance
from .linkages import trace


def evaluate(points: list[Point]) -> dict:
    """给定足端轨迹点列，计算步幅/平底度/抬腿高度/闭合误差。

    坐标约定：y 越小越靠下，足端轨迹的最低点 y_min 就是地面；
    抬腿是足端向 y_max（更高处）运动。接地推进段是贴着 y_min 的那段平坦轨迹。
    """
    if len(points) < 8:
        return {"ok": False, "reason": "轨迹点不足"}

    xs = [p.x for p in points]
    ys = [p.y for p in points]
    y_max, y_min = max(ys), min(ys)
    clearance = y_max - y_min
    # 接地容差取抬腿高度的 12%：贴着最低点 y_min 的那一段就是足端「贴地滑行」区。
    # 太小会漏点，太大会把抬腿段算进来。Jansen 腿约有一半的采样点落在此区。
    tol = min(max(clearance * 0.12, 2.0), 15.0)

    stance = [p for p in points if p.y <= y_min + tol]
    stance_x = [p.x for p in stance]
    stride = max(stance_x) - min(stance_x) if stance_x else 0.0
    stance_ys = [p.y for p in stance]
    flatness = (max(stance_ys) - min(stance_ys)) if stance_ys else 0.0

    closure = distance(points[0], points[-1])
    return {
        "ok": True,
        "stride": round(stride, 3),
        "flatness": round(flatness, 3),
        "clearance": round(clearance, 3),
        "closure_error": round(closure, 4),
        "stance_fraction": round(len(stance) / len(points), 3),
        "ground_y": round(y_min, 3),
    }


def evaluate_trace(result: dict) -> dict:
    """对 linkages.trace() 的结果整体评价，含合法性。"""
    if not result["valid"]:
        return {
            "ok": False,
            "valid": False,
            "failure_count": len(result["failures"]),
            "first_failure": result["failures"][0] if result["failures"] else None,
        }
    metrics = evaluate(result["points"])
    metrics["valid"] = True
    return metrics


def score(m: dict) -> float:
    """把三项指标压成一个 0-100 的综合分，用于方案排序。

    步幅越大越好、平底度越小越好、抬腿高度适中越好（太低不能越障，
    太高浪费能量）；闭合误差大直接扣分。
    """
    if not m.get("ok") or not m.get("valid"):
        return 0.0
    stride_part = min(m["stride"] / 75.0, 1.0) * 45.0
    flat_part = max(0.0, 1.0 - m["flatness"] / 8.0) * 35.0
    clr_part = max(0.0, 1.0 - abs(m["clearance"] - 25.0) / 40.0) * 15.0
    close_part = max(0.0, 1.0 - m["closure_error"] / 5.0) * 5.0
    return round(stride_part + flat_part + clr_part + close_part, 2)
