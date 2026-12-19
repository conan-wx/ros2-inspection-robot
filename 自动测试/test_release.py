"""用量测序列测试起步门槛，再用完整地图检查行人折返。"""
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"程序源码/inspection_patrol"))
from inspection_patrol.core import Controller, RANGES, load_scene, nav_map, run
from inspection_patrol.release import ClearToGo
from inspection_patrol.walker import walker_xy


class ClearObservationTests(unittest.TestCase):
    def setUp(self):
        self.pose = (3., 2.05, math.pi/2)
        self.sc = load_scene("junction")
        self.c = Controller(nav_map(self.sc), clear_frames=3)
        self.clear = [8.0]*len(RANGES)
        self.hit = self.clear.copy()
        self.hit[60] = 0.4

    def tick(self,t,scan):
        v,w = self.c.step(t,self.pose,scan)
        return (self.c.observation[1], v, w)

    def test_release_on_third_scan_not_after_three_intervals(self):
        for t,z,n in [(0,self.hit,0),(.1,self.clear,1),(.2,self.clear,2)]:
            self.assertEqual(self.tick(t,z),(n,0.,0.))
        self.assertEqual(self.tick(.3,self.clear),(3,.06,0.))
        self.assertEqual(self.c.gate.events, [{"event":"stop","time_s":0},{"event":"restart","time_s":.3}])

    def test_obstacle_after_two_clear_scans(self):
        for i,z,n in [(0,self.hit,0),(1,self.clear,1),(2,self.clear,2),(3,self.hit,0),(4,self.clear,1),(5,self.clear,2)]:
            self.assertEqual(self.tick(i*.1,z),(n,0.,0.))
        self.assertEqual(self.tick(.6,self.clear),(3,.06,0.))

    def test_gap_duplicate_and_decreasing_timestamp(self):
        self.tick(0,self.hit)
        for t,n in [(.1,1),(.2,2),(.4,1),(.4,0),(.3,0),(.5,1),(.6,2)]:
            self.assertEqual(self.tick(t,self.clear),(n,0.,0.))
        self.assertEqual(self.tick(.7,self.clear),(3,.06,0.))

    def test_stale_while_tracking_requires_new_observations(self):
        self.assertEqual(self.tick(0.,self.clear)[1], .06)
        self.assertEqual(self.tick(0.,self.clear),(0,0.,0.))
        self.assertEqual(self.tick(.1,self.clear),(1,0.,0.))
        self.assertEqual(self.tick(.2,self.clear),(2,0.,0.))
        self.assertEqual(self.tick(.3,self.clear),(3,.06,0.))

    def test_incomplete_invalid_and_missing_are_not_clear(self):
        for bad in ([], [8.]*(len(RANGES)-1),
                    [float("nan")]+[8.]*(len(RANGES)-1), [float("inf")]+[8.]*(len(RANGES)-1),
                    [-.01]+[8.]*(len(RANGES)-1)):
            with self.subTest(bad=bad[:1]):
                gate = Controller(nav_map(self.sc), clear_frames=3)
                for i,z in enumerate([self.hit,self.clear,self.clear,bad,self.clear,self.clear,self.clear]):
                    cmd = gate.step(i*.1,self.pose,z)
                    self.assertEqual(gate.observation[1],(0,1,2,0,1,2,3)[i])
                    self.assertEqual(cmd,(0.,0.) if i<6 else (.06,0.))

    def test_alternating_short_clear_intervals_cannot_extend_wait(self):
        for i in range(120):
            self.assertEqual(self.tick(i*.1,self.hit if i%3==0 else self.clear)[1:],(0.,0.))
        self.assertEqual(self.c.state,"blocked")
        self.assertEqual(self.c.gate.events[-1],{"event":"timeout","time_s":11.9})

    def test_1_frame_is_the_default_and_conflicting_options_rejected(self):
        self.assertEqual(Controller(nav_map(self.sc)).gate.frames,1)
        for value in (0,2,4,-1,True,3.0):
            with self.assertRaises(ValueError):
                ClearToGo(value)
        with self.assertRaises(ValueError):
            Controller(nav_map(self.sc),replan_on_block=True,clear_frames=3)

    def test_controller_does_not_need_person_or_scene_labels(self):
        self.assertEqual(set(self.c.sc),{"bounds","shelves","waypoints","robot_radius"})
        self.assertNotIn("walker_origin",self.c.sc)

    def test_world_continuity_and_walker_speed(self):
        for case in ("walk_clear","walk_return","walk_stay","walk_park"):
            p = walker_xy(0.,case,self.sc)
            # 样条为分段直线；每段速度不超过 1 m/s，即使正好跨过折点也成立。
            for k in range(1,4001):
                q = walker_xy(k*.01,case,self.sc)
                self.assertLessEqual(math.dist(p,q),.01000000001)
                p=q
            self.assertEqual(walker_xy(1.5,case,self.sc),walker_xy(4.2,case,self.sc))

    def test_two_policies_share_world_but_not_their_commands(self):
        a,ma = run("walk_return",scene=self.sc)
        b,mb = run("walk_return",scene=self.sc,clear_frames=3)
        self.assertEqual([r[6:8] for r in a],[r[6:8] for r in b[:len(a)]])
        self.assertEqual((ma["waypoints_reached"],mb["waypoints_reached"]),(4,4))
        self.assertEqual(a[51][2]-a[47][2],2.11-2.05)
        self.assertEqual(b[51][2]-b[47][2],0.)
        self.assertEqual([b[k][-2] for k in (47,48,49,70,71,72)],[1,2,0,1,2,3])
        self.assertTrue(all(r[4:6]==[0.,0.] for r in b[20:72]))

    def test_fixed_occupancy_times_out(self):
        rows,r = run("walk_stay",scene=self.sc,clear_frames=3)
        self.assertEqual((r["status"],r["waypoints_reached"],r["duration_s"]),("blocked",0,13.9))
        self.assertTrue(all(x[4:6]==[0.,0.] for x in rows[20:]))
        self.assertEqual(r["wait_s"],12.0)
