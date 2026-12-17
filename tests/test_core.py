"""核心回归测试。运行：python -m unittest discover -s tests"""

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from core.geometry import GeometryError, circle_intersections, Point
from core.linkages import JANSEN, PRESETS, solve_jansen, trace
from core.metrics import evaluate_trace, score


class TestGeometry(unittest.TestCase):
    def test_circle_intersections_basic(self):
        a, b = circle_intersections(Point(0, 0), 5, Point(6, 0), 5)
        self.assertAlmostEqual(a.x, 3.0)
        self.assertAlmostEqual(a.y, 4.0)
        self.assertAlmostEqual(b.y, -4.0)

    def test_no_solution_raises(self):
        with self.assertRaises(GeometryError):
            circle_intersections(Point(0, 0), 2, Point(100, 0), 3)


class TestLinkage(unittest.TestCase):
    def test_default_pose_branch_continuity(self):
        prev = None
        for angle in range(0, 360, 5):
            pose = solve_jansen(JANSEN.defaults, angle, prev)
            if prev is not None:
                self.assertLess(
                    abs(pose["foot"].x - prev["foot"].x), 20,
                    f"足端在 {angle}° 发生跳变",
                )
            prev = pose

    def test_default_full_cycle_valid(self):
        r = trace(JANSEN, JANSEN.defaults, 360)
        self.assertTrue(r["valid"], f"默认参数整周有 {len(r['failures'])} 处无解")
        m = evaluate_trace(r)
        self.assertTrue(m["ok"])
        self.assertGreater(m["stride"], 50, "真实步幅应为接地平底段的 x 跨度")
        self.assertLess(m["flatness"], 5)
        self.assertLess(m["closure_error"], 3)
        self.assertAlmostEqual(m["ground_y"], min(p.y for p in r["points"]), places=2)

    def test_all_presets_feasible(self):
        for key, preset in PRESETS.items():
            with self.subTest(preset=key):
                r = trace(JANSEN, preset["params"], 360)
                self.assertTrue(r["valid"], f"{key} 有 {len(r['failures'])} 处无解")
                self.assertTrue(evaluate_trace(r)["ok"])

    def test_preset_differences_are_real(self):
        def m(key):
            return evaluate_trace(trace(JANSEN, PRESETS[key]["params"], 360))

        self.assertGreater(m("longstride")["stride"], m("standard")["stride"])
        self.assertGreater(m("highstep")["clearance"], m("standard")["clearance"])

    def test_invalid_params_are_reported(self):
        bad = {**JANSEN.defaults, "a": 5.0, "b": 100.0}  # 必然某角无解
        r = trace(JANSEN, bad, 120)
        self.assertFalse(r["valid"])
        self.assertTrue(r["failures"])
        m = evaluate_trace(r)
        self.assertFalse(m["valid"])
        self.assertEqual(score(m), 0.0)


if __name__ == "__main__":
    unittest.main()
