"""有/无旁路正反例与观测条件。"""
import math
import sys
import unittest
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"程序源码/inspection_patrol"))
from inspection_patrol.core import Controller, RANGES, load_scene, run, scan
from inspection_patrol.detour import BlockReplanner, observed_box


class FixedObstruction(unittest.TestCase):
    def setUp(self):
        self.sc = load_scene("transfer")
        self.pose = (1.0, 1.516, math.pi/2)
        self.ranges = scan(self.pose, (1.0, 2.45), self.sc)

    def test_shelves_alone_cannot_be_new_obstacles(self):
        z = scan(self.pose, (101, 101), self.sc)
        self.assertIsNone(observed_box(self.pose,z,RANGES,self.sc))
        bare = dict(self.sc, shelves=[])
        self.assertIsNone(observed_box(self.pose,scan(self.pose,(101,101),bare),RANGES,bare))

    def test_planner_does_not_consume_dynamic_truth(self):
        # 规划器只给静态地图，去掉行人路径与圆盘半径仍得到同一观测和重规划。
        sc = {k: self.sc[k] for k in ("bounds","shelves","waypoints","robot_radius")}
        r = BlockReplanner()
        for j in range(21):
            p = r.sample(j*.1,self.pose,self.ranges,RANGES,sc,0,self.sc['waypoints'][0])
        self.assertIsNotNone(p)
        self.assertEqual(r.events[0]['observed_box_m'], [0.712,2.15,1.288,2.866])
        self.assertEqual(p[-1], tuple(self.sc['waypoints'][0]))
        self.assertIsNone(r.sample(2.1,self.pose,self.ranges,RANGES,sc,0,self.sc['waypoints'][0]))
        self.assertEqual(len(r.events),1)

    def test_time_gap_and_duplicate_reset_confirmation(self):
        r = BlockReplanner()
        def obs(t):
            return r.sample(t,self.pose,self.ranges,RANGES,self.sc,0,self.sc['waypoints'][0])
        for j in range(19):
            self.assertIsNone(obs(.1*j))
        self.assertIsNone(obs(2.1))
        self.assertIsNone(obs(2.1))
        for j in range(1,20):
            self.assertIsNone(obs(2.1+j*.1))
        self.assertEqual(r.events,[])
        self.assertIsNotNone(obs(4.1))

    def test_changing_return_restarts_two_second_clock(self):
        r=BlockReplanner()
        z2=scan(self.pose,(1.12,2.43),self.sc)
        for j in range(31):
            z=self.ranges if j%2 else z2
            self.assertIsNone(r.sample(j*.1,self.pose,z,RANGES,self.sc,0,self.sc['waypoints'][0]))
        self.assertFalse(r.events)

    def test_default_policy_matches_explicit_off(self):
        self.assertIsNone(Controller(self.sc).replanner)
        a=run("blocked",scene=self.sc)
        self.assertEqual(a,run("blocked",scene=self.sc,replan_on_block=False))
        self.assertNotIn("replans", a[1])
        self.assertEqual(a[1]["status"],"blocked")

    def test_bypass_reaches_same_points_with_clearance(self):
        _, m = run("blocked", scene=self.sc, replan_on_block=True)
        self.assertEqual([x["id"] for x in m["inspections"]],[1,2,3,4])
        self.assertEqual(len(m["replans"]),1)
        self.assertEqual(m["replans"][0]["result"],"found")
        self.assertAlmostEqual(m["replans"][0]["time_s"]-m["replans"][0]["observation_start_s"],2.0)
        self.assertGreaterEqual(m["min_clearance_m"],0.10)

    def test_no_passage_keeps_both_commands_zero(self):
        sc=load_scene("gate"); rows,m=run("blocked",scene=sc,replan_on_block=True)
        self.assertEqual(m["status"],"blocked")
        self.assertEqual([e["result"] for e in m["replans"]],["no_path"])
        t=m["replans"][0]["observation_start_s"]
        self.assertTrue(all(r[4:6]==[0.0,0.0] for r in rows if r[0]>=t))
        self.assertEqual(m["wait_s"],12.0)
        self.assertEqual(run("empty",scene=sc)[1]["waypoints_reached"],4)
