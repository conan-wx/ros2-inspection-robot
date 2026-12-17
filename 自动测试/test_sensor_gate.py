import math
import sys
import unittest
from pathlib import Path

sys.path.insert(
    0, str(Path(__file__).resolve().parents[1] / "程序源码" / "inspection_patrol")
)
from inspection_patrol.robustness import SensorGate, run_trial
from inspection_patrol.core import RANGES


class TestSensorGate(unittest.TestCase):
    def test_missing_stop_and_double_confirmation(self):
        gate = SensorGate("brake")
        pose = (1.0, 1.0, 0.0)
        ranges = [8.0] * len(RANGES)
        self.assertGreater(gate.tick(0.0, pose, ranges)[0][0], 0.0)
        self.assertEqual(gate.tick(0.1, pose, None), ((0.0, 0.0), "sensor_stop", False))
        self.assertEqual(gate.tick(0.2, pose, ranges), ((0.0, 0.0), "checking", True))
        self.assertGreater(gate.tick(0.3, pose, ranges)[0][0], 0.0)
        self.assertEqual(gate.restarts, 1)

    def test_nan_and_missing_pose(self):
        gate = SensorGate("brake")
        p = (1.0, 1.0, 0.0)
        z = [8.0] * len(RANGES)
        z[7] = math.nan
        self.assertEqual(gate.tick(0.0, p, z)[0], (0.0, 0.0))
        self.assertEqual(gate.tick(0.1, None, [8.0] * len(RANGES))[0], (0.0, 0.0))

    def test_permanent_outage_latches(self):
        gate = SensorGate("brake")
        p = (1.0, 1.0, 0.0)
        for i in range(39):
            self.assertEqual(gate.tick(i * 0.1, p, None)[1], "sensor_stop")
        self.assertEqual(gate.tick(3.9, p, None)[1], "sensor_abort")
        self.assertEqual(gate.tick(4.0, p, [8.0] * len(RANGES))[1], "sensor_abort")

    def test_crossing_loss(self):
        guard, _ = run_trial("mixed", 11, "brake")
        baseline, _ = run_trial("mixed", 11, "hold")
        self.assertEqual(guard["status"], "complete")
        self.assertEqual(guard["invalid_nonzero_steps"], 0)
        self.assertEqual(guard["recoveries"], 3)
        self.assertEqual(baseline["status"], "collision")
        self.assertGreater(baseline["max_motion_during_one_outage_m"], 0.7)

    def test_nominal_regression(self):
        m, _ = run_trial("clean", 11, "brake")
        self.assertEqual(
            (m["stations"], m["duration_s"], m["min_clearance_m"]), (4, 52.7, 0.26)
        )
