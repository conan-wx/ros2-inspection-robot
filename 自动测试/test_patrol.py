import math, sys, unittest
from pathlib import Path

sys.path.insert(
    0, str(Path(__file__).resolve().parents[1] / "程序源码" / "inspection_patrol")
)
from inspection_patrol.core import (
    DT,
    RANGES,
    SCENE,
    advance,
    body_gap,
    dist,
    linefree,
    ray_box,
    route,
    run,
    scan,
)


class PatrolTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cases = {k: run(k) for k in ("crossing", "empty", "blocked")}

    def test_no_crossing(self):
        r, s = self.cases["empty"]
        self.assertEqual(s["status"], "complete")
        self.assertEqual(s["wait_s"], 0)

    def test_crossing(self):
        r, s = self.cases["crossing"]
        self.assertEqual([a["id"] for a in s["inspections"]], [1, 2, 3, 4])
        self.assertTrue(all(a["position_error_m"] <= 0.095 for a in s["inspections"]))
        self.assertGreater(s["wait_s"], 0)
        self.assertEqual(r[-1][-1], "complete")
        self.assertLess(s["duration_s"], 65.0)
        self.assertGreater(s["duration_s"], self.cases["empty"][1]["duration_s"])

    def test_body_clearance(self):
        for rows, s in self.cases.values():
            self.assertTrue(all(body_gap(i[1], i[2], i[6:8]) >= 0.20 for i in rows))

    def test_hold_zero(self):
        for rows, _ in self.cases.values():
            for r in rows:
                if r[-1] in ("yield", "inspect", "complete", "blocked"):
                    self.assertEqual(r[4:6], [0.0, 0.0])

    def test_blocked(self):
        rows, s = self.cases["blocked"]
        self.assertEqual(s["status"], "blocked")
        self.assertAlmostEqual(s["wait_s"], 12.0)
        self.assertEqual(s["waypoints_reached"], 0)
        stopped = [r for r in rows if r[-1] in ("yield", "blocked")]
        self.assertEqual(len(set((r[1], r[2]) for r in stopped)), 1)

    def test_segments(self):
        a = SCENE["start"][:2]
        bends = []
        for b in SCENE["waypoints"]:
            p = route(a, b)
            self.assertEqual(p[0], tuple(a))
            self.assertEqual(p[-1], tuple(b))
            self.assertTrue(all(linefree(i, j, SCENE) for i, j in zip(p, p[1:])))
            bends.append(len(p))
            a = b
        self.assertGreater(max(bends), 2)

    def test_exact_arc(self):
        x, y, t = advance((0, 0, 0), 1, 1, math.pi / 2)
        self.assertAlmostEqual(x, 1)
        self.assertAlmostEqual(y, 1)
        self.assertAlmostEqual(t, math.pi / 2)

    def test_ray_geometry(self):
        self.assertAlmostEqual(ray_box(1, 1, 1, 0, [2, 0, 4, 3]), 1)
        s = scan((1.0, 1.0, 0.0), (2.4, 1.0))
        self.assertEqual(len(s), len(RANGES))
        self.assertAlmostEqual(s[len(s) // 2], 1.10)
        self.assertAlmostEqual(s[0], 1.0)

    def test_trace_steps(self):
        for rows, _ in self.cases.values():
            for a, b in zip(rows, rows[1:]):
                x, y, h = advance(a[1:4], a[4], a[5])
                self.assertLess(dist((x, y), b[1:3]), 1e-6)
                self.assertLessEqual(a[4], 0.62)
                self.assertLessEqual(abs(a[5]), 1.35)

    def test_repeatability(self):
        rs, metrics = run("crossing")
        self.assertEqual((rs, metrics), self.cases["crossing"])


if __name__ == "__main__":
    unittest.main()
