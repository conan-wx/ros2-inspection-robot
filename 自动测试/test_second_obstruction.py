"""双占位的同条件对照、无路停车、观测记忆和跨目标复位。"""
import copy
import math
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "程序源码/inspection_patrol"))
from inspection_patrol.core import (
    Controller, RANGES, fields, load_scene, nav_map, run, scan, world_scan,
)
from inspection_patrol.detour import BlockReplanner
from inspection_patrol.reobserve import replay


class SecondObstruction(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sc = load_scene("junction")
        cls.single, cls.dual = [run("double", scene=cls.sc, replan_on_block=True,
                                    max_replans=n) for n in (1, 2)]

    def test_pair_only_changes_at_second_observation(self):
        a, ma = self.single
        b, mb = self.dual
        self.assertEqual((ma["status"], ma["waypoints_reached"]), ("blocked", 0))
        self.assertEqual((mb["status"], [e["id"] for e in mb["inspections"]]),
                         ("complete", [1, 2, 3, 4]))
        self.assertEqual(ma["replans"][0]["path_m"], mb["replans"][0]["path_m"])
        events = mb["replans"]
        self.assertEqual([e["attempt"] for e in events], [1, 2])
        self.assertEqual(events[1]["retained_boxes_m"], [e["observed_box_m"] for e in events])
        split = round(events[1]["time_s"]/.1)
        self.assertEqual(a[:split+1], b[:split+1])
        self.assertTrue(all(r[4:6] == [0., 0.] for r in a[split:]))
        self.assertGreater(mb["min_clearance_m"], 0.10)

    def test_each_scan_uses_nearest_hit_per_beam(self):
        poses = [self.sc["start"], (2.3, 3., math.pi/2)]
        for p in poses:
            a, b = self.sc["double_blocks"]
            z = world_scan(p, (a,b), self.sc)
            self.assertEqual(z, list(map(min, zip(scan(p,a,self.sc), scan(p,b,self.sc)))))
        self.assertNotIn("double_blocks", Controller(self.sc).sc)
        self.assertEqual(len(fields("double")), len(fields("blocked"))+2)

    def test_same_object_three_times_and_different_view(self):
        rows, r = replay()
        self.assertEqual(len(r["visible_windows_s"]), 3)
        self.assertTrue(all(t1-t0 >= 2. for t0,t1 in r["visible_windows_s"]))
        self.assertGreater(len({row[5:9] for row in rows if row[4]}), 1)
        self.assertEqual(len(r["replans"]), 1)
        self.assertEqual(r["replans"][0]["result"], "found")

    def test_temporal_gate_distinct_second_and_budget_reset(self):
        nav = nav_map(self.sc)
        first, second = nav["waypoints"][0], nav["waypoints"][1]
        p = (3., 2.05, math.pi/2)
        q = (2.258618, 3.050680, 1.469191)
        obs = self.sc["double_blocks"]
        z1, z2 = world_scan(p,obs,self.sc), world_scan(q,obs,self.sc)
        planner = BlockReplanner(2)
        for j in range(21):
            planner.sample(.1*j,p,z1,RANGES,nav,0,first)
        self.assertEqual(len(planner.events),1)
        for j in range(21, 40):  # 第二处只看了 1.8 s。
            self.assertIsNone(planner.sample(.1*j,q,z2,RANGES,nav,0,first))
        planner.sample(4.,q,[8.]*120,RANGES,nav,0,first)
        for j in range(41,61):
            self.assertIsNone(planner.sample(.1*j,q,z2,RANGES,nav,0,first))
        self.assertIsNotNone(planner.sample(6.1,q,z2,RANGES,nav,0,first))
        saved = copy.deepcopy(planner.events[-1]["retained_boxes_m"])
        for j in range(62,85):
            planner.sample(.1*j,p,z1,RANGES,nav,0,first)
        self.assertEqual(len(planner.events), 2)
        # 进入下一目标再看到第一件货，可重新申请；上一目标的档案没有被修改。
        for j in range(85,106):
            planner.sample(.1*j,p,z1,RANGES,nav,1,second)
        self.assertEqual(len(planner.events), 3)
        self.assertEqual(planner.events[-1]["attempt"], 1)
        self.assertEqual(planner.events[1]["retained_boxes_m"], saved)

    def test_old_first_box_really_sent_back_to_search(self):
        nav = nav_map(self.sc)
        poses = [(3.,2.05,math.pi/2), (2.258618,3.050680,1.469191)]
        planner = BlockReplanner(2)
        seen = []
        def record(p, goal, sc):
            seen.append(tuple(sc["shelves"]))
            raise ValueError("无路")
        with patch("inspection_patrol.core.route", record):
            for i,p in enumerate(poses):
                ranges = world_scan(p,self.sc["double_blocks"],self.sc)
                for k in range(21):
                    planner.sample(i*3+k*.1,p,ranges,RANGES,nav,0,nav["waypoints"][0])
        self.assertEqual(len(seen),2)
        self.assertEqual(seen[0], seen[1][:-1])
        self.assertEqual(len(seen[1]), len(nav["shelves"])+2)

    def test_no_path_stops_both_commands(self):
        rows, m = run("blocked",scene=load_scene("gate"),replan_on_block=True,max_replans=2)
        self.assertEqual((m["status"], len(m["replans"])), ("blocked", 1))
        self.assertEqual(m["replans"][0]["result"], "no_path")
        since = m["replans"][0]["observation_start_s"]
        self.assertTrue(all(r[4:6]==[0., 0.] for r in rows if r[0]>=since))
