"""冒烟验证：默认 Jansen 参数必须走出闭合、带平底段的轨迹。

运行：python examples/verify.py
这是整个项目的地基测试——它不过，后面所有前端和文档都没意义。
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from core.linkages import JANSEN, trace
from core.metrics import evaluate_trace, score


def main() -> int:
    result = trace(JANSEN, JANSEN.defaults, samples=360)
    m = evaluate_trace(result)
    print(f"腿型: {JANSEN.name}")
    print(f"整周可解: {result['valid']}  采样点: {len(result['points'])}  失败: {len(result['failures'])}")
    if result["failures"]:
        print(f"首个失败: {result['failures'][0]}")
    if m.get("ok"):
        print(f"步幅 stride      = {m['stride']}")
        print(f"平底度 flatness  = {m['flatness']}")
        print(f"抬腿高度 clearance = {m['clearance']}")
        print(f"闭合误差 closure  = {m['closure_error']}")
        print(f"接地占比          = {m['stance_fraction']}")
        print(f"综合分 score      = {score(m)}")

    ys = [p.y for p in result["points"]]
    xs = [p.x for p in result["points"]]
    print(f"足端 x 范围: [{min(xs):.1f}, {max(xs):.1f}]  y 范围: [{min(ys):.1f}, {max(ys):.1f}]")

    ok = (
        result["valid"]
        and m.get("ok")
        and m["stride"] > 10
        and m["flatness"] < 5
        and m["closure_error"] < 3
    )
    print("VERIFY:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
