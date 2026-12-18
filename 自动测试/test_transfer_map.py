import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "程序源码/inspection_patrol"))
from inspection_patrol.core import load_scene, person, route, scan


class TransferMapTests(unittest.TestCase):
    def test_map_selector_and_separate_resources(self):
        with self.assertRaises(ValueError):
            load_scene("../scene.json")
        a = load_scene("transfer")
        b = load_scene("warehouse")
        self.assertNotEqual(a["bounds"], b["bounds"])
        self.assertNotEqual(a["waypoints"], b["waypoints"])
        a["waypoints"].clear()
        self.assertTrue(load_scene("transfer")["waypoints"])

    def test_laser_in_transfer_world(self):
        sc = load_scene("transfer")
        # 转运区，在 (5, 4.5) 朝北、南量到两侧货架；朝东量到 x=10 的墙。
        ranges = scan((5, 4.5, 0), (1, 1), sc)
        for idx, expected in ((90, 1.0), (30, 0.65), (60, 5.0)):
            self.assertAlmostEqual(ranges[idx], expected, places=7)

    def test_route_around_transfer_shelf(self):
        sc = load_scene("transfer")
        # 从货架正下方到正上方，直线穿架，绕行应保留至少一个转折点。
        pts = route((5, 2), (5, 4.7), sc)
        self.assertEqual(pts[0], (5, 2))
        self.assertEqual(pts[-1], (5, 4.7))
        self.assertGreater(len(pts), 2)
        radius = sc["robot_radius"]
        for a, b in zip(pts, pts[1:]):
            n = math.ceil(math.dist(a, b)/0.01)
            for j in range(n+1):
                x, y = (a[k] + (b[k]-a[k])*j/n for k in (0, 1))
                west, south, east, north = sc["bounds"]
                self.assertGreater(min(x-west, east-x, y-south, north-y), radius)
                for l, bot, r, top in sc["shelves"]:
                    self.assertGreater(math.hypot(max(l-x, 0, x-r), max(bot-y, 0, y-top)), radius)

    def test_transfer_obstacle_motion(self):
        s = load_scene("transfer")
        start, end = map(tuple, s["crossing"])
        stop = tuple(s["crossing_stop"])
        self.assertEqual(person(0, "crossing", s), start)
        self.assertEqual(person(3, "crossing", s), stop)
        self.assertEqual(person(9, "crossing", s), end)
        self.assertEqual(person(1, "blocked", s), stop)
        self.assertEqual(person(1, "empty", s), end)
