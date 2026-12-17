import csv
from itertools import product
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(
    0, str(Path(__file__).resolve().parents[1] / "程序源码" / "inspection_patrol")
)
from inspection_patrol import braking as b


class BrakingTests(unittest.TestCase):
    def test_stationary_distance_closed_form(self):
        p = b.Parameters(0.10, 0.10, 2.4, 0.025)
        r, obstruction, motion = b.trial("占道", p)
        observed_x = b.START_SPEED * r["scan_trigger_s"]
        distance = b.START_SPEED * (p.delivery_s + p.reaction_s) + b.START_SPEED**2 / (
            2 * p.decel_m_s2
        )
        self.assertAlmostEqual(r["detection_to_stop_m"], distance)
        self.assertAlmostEqual(motion.x_v(motion.stop)[0], observed_x + distance)
        self.assertAlmostEqual(
            r["min_clearance_m"], obstruction.x - observed_x - distance - b.RADII
        )
        self.assertEqual(motion.x_v(4.5)[1], 0.0)

    def test_sample_and_latency(self):
        p = b.Parameters(0.35, 0.2, 1.2, 0.025)
        r, _, _ = b.trial("慢速横穿", p)
        self.assertAlmostEqual((r["scan_trigger_s"] - p.phase_s) / b.SCAN_PERIOD, 25.0)
        self.assertAlmostEqual(
            r["scan_delivered_s"] - r["scan_trigger_s"], p.delivery_s
        )
        self.assertAlmostEqual(r["brake_begin_s"] - r["scan_delivered_s"], p.reaction_s)
        self.assertAlmostEqual(r["nominal_stop_s"] - r["brake_begin_s"], 0.75)

    def test_finite_deceleration_boundary(self):
        m = b.Motion(0.7, 1.2)
        self.assertAlmostEqual(m.x_v(0.7)[1], 0.9)
        self.assertAlmostEqual(m.x_v(1.0)[1], 0.54)
        self.assertAlmostEqual(m.x_v(1.0)[0], 0.846)
        self.assertAlmostEqual(m.x_v(2.0)[0], 0.9675)

    def test_crossing_is_not_frozen_when_braked(self):
        r, obst, motion = b.trial("慢速横穿", b.Parameters(0.0, 0.1, 1.2, 0.025))
        self.assertEqual(motion.x_v(motion.stop + 0.05)[1], 0.0)
        self.assertNotEqual(obst.y(motion.stop), obst.y(motion.stop + 0.05))
        self.assertGreater(r["closest_s"], r["nominal_stop_s"])

    def test_contact_between_lidar_samples(self):
        obst = b.Obstacle(0.53, -2.19, 0.0, 30.0, 0.20)
        m = b.Motion(0.0, 1e6)
        for t in (0.05, 0.10):
            self.assertGreater(math.hypot(obst.x - m.x_v(t)[0], obst.y(t)) - b.RADII, 0)
        d, tc, t0 = b.continuous_geometry(obst, m)
        self.assertLess(d, 0)
        self.assertAlmostEqual(tc, 0.073, places=6)
        self.assertTrue(0.05 < t0 < tc)

    def test_continuous_result_against_dense_reference(self):
        for name, delivery, reaction, decel in product(
            b.MODES, (0.0, 0.35), (0.0, 0.3), (0.6, 2.4)
        ):
            r, o, m = b.trial(name, b.Parameters(delivery, reaction, decel, 0.025))
            grid = [
                math.hypot(o.x - m.x_v(i / 1000)[0], o.y(i / 1000)) - b.RADII
                for i in range(4501)
            ]
            self.assertLessEqual(r["min_clearance_m"], min(grid) + 1e-6)
            self.assertLessEqual(
                min(grid) - r["min_clearance_m"],
                (b.START_SPEED + abs(o.vy)) * 0.0005 + 1e-6,
            )
            if r["first_contact_s"] is not None:
                t = r["first_contact_s"]
                self.assertAlmostEqual(
                    math.hypot(o.x - m.x_v(t)[0], o.y(t)) - b.RADII, 0, places=5
                )

    def test_borderline_tangent_is_contact(self):
        obstacle = b.Obstacle(0.54 + b.START_SPEED**2 / 4, 0.0, 0.0, 0.0, 0.0)
        d, t, contact = b.continuous_geometry(obstacle, b.Motion(0.0, 2.0))
        self.assertAlmostEqual(d, 0.0)
        self.assertAlmostEqual(contact, 0.45)

    def test_sweep_keeps_both_outcomes_and_failure_trajectory(self):
        with tempfile.TemporaryDirectory() as folder:
            p = Path(folder)
            m = b.run_sweep(p)
            self.assertEqual(m["总次数"], 384)
            self.assertEqual(m["接触次数"], 308)
            self.assertEqual(m["无接触样例"]["status"], "无接触")
            self.assertEqual(m["接触样例"]["status"], "接触")
            with (p / "接触样例.csv").open() as f:
                r = list(csv.DictReader(f))
            self.assertAlmostEqual(
                float(r[-1]["t_s"]), m["接触样例"]["first_contact_s"]
            )
            self.assertAlmostEqual(float(r[-1]["clearance_m"]), 0, places=5)
            self.assertTrue(all(float(r["clearance_m"]) >= -1e-6 for r in r))

    def test_invalid_sweep_settings_rejected(self):
        for args in [
            (0.0, 0.0, 0.0, 0.0),
            (-1.0, 0.0, 1.0, 0.0),
            (0.0, float("inf"), 1.0, 0.0),
            (0.0, 0.0, 1.0, 0.05),
        ]:
            with self.assertRaises(ValueError):
                b.Parameters(*args)


if __name__ == "__main__":
    unittest.main()
