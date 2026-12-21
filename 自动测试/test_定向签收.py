"""第十版：位置圈、环绕误差、按仿真时标计时和世界侧卡转。"""
import math
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"程序源码/inspection_patrol"))
from inspection_patrol import core
from inspection_patrol.定向 import HeadingGate, TICK, applied_turn, error


class HeadingTests(unittest.TestCase):
    def test_short_arc_across_pi(self):
        for goal,measured,diff in [(-179,179,2),(179,-179,-2),(180,-180,0),(350,10,-20)]:
            delta=error(math.radians(goal),math.radians(measured))
            self.assertAlmostEqual(math.degrees(delta),diff)
        for delta in [-2.9,2.9]:
            self.assertEqual(HeadingGate().observe(0,True,delta)[1],math.copysign(1.35,delta))

    def test_closed_band_and_duration(self):
        for deg in (-5,0,5):
            g=HeadingGate()
            for k in range(8):
                self.assertEqual(g.observe(k*TICK,True,math.radians(deg)),("inspect_heading",0.0))
            self.assertAlmostEqual(g.duration,0.7)
            self.assertEqual(g.observe(8*TICK,True,math.radians(deg)),("signed",0.0))
        for deg in (-5.00001,5.00001):
            self.assertEqual(HeadingGate().observe(0,True,math.radians(deg))[0],"align")

    def test_reset_on_exit_or_heading_error(self):
        for inside,delta in [(False,0),(True,.12)]:
            g=HeadingGate()
            for k in range(8): g.observe(k*TICK,True,0)
            g.observe(8*TICK,inside,delta)
            self.assertEqual(g.duration,0)
            for k in range(9,17):
                self.assertEqual(g.observe(k*TICK,True,0)[0],"inspect_heading")
            self.assertEqual(g.observe(17*TICK,True,0)[0],"signed")

    def test_stale_duplicate_and_missing(self):
        g=HeadingGate()
        for k in range(8): g.observe(k*TICK,True,0)
        for _ in range(5): self.assertEqual(g.observe(7*TICK,True,2)[0],"inspect_heading")
        self.assertEqual(g.observe(5*TICK,True,0)[0],"stale")
        self.assertAlmostEqual(g.duration,.7)
        self.assertEqual(g.observe(9*TICK,True,0)[0],"inspect_heading")
        self.assertEqual(g.duration,0)
        for k in range(10,17): g.observe(k*TICK,True,0)
        self.assertEqual(g.observe(17*TICK,True,0)[0],"signed")

    def test_turn_timeout_and_last_tick(self):
        g=HeadingGate()
        for k in range(80): self.assertEqual(g.observe(k*TICK,True,1.)[0],"align")
        self.assertEqual(g.observe(80*TICK,True,1.),("alignment_timeout",0))
        g=HeadingGate()
        for k in range(72): g.observe(k*TICK,True,1.)
        for k in range(72,80): self.assertEqual(g.observe(k*TICK,True,0.)[0],"inspect_heading")
        self.assertEqual(g.observe(80*TICK,True,0.),("signed",0))

    def test_controller_duplicate_cannot_sign_next_point(self):
        c=core.Controller(core.SCENE,heading_check=True);pt=core.SCENE["waypoints"][0]
        p=(*pt,math.pi/2)
        for k in range(9): c.step(k/10,p,[8.]*120)
        self.assertEqual(len(c.arrivals),1)
        for t in [.8,.8,.7]: self.assertEqual(c.step(t,p,[8.]*120),(0.,0.))
        self.assertEqual(len(c.arrivals),1)
        self.assertIsNone(c.poly)

    def test_evidence_sign_check(self):
        # +90 与 −90 不是同一方向；±180 表示同一朝向。
        from runpy import run_path
        module=run_path(str(Path(__file__).resolve().parents[1]/"复现工具/定向签收验收.py"))
        self.assertEqual(module["angular_distance_deg"](90,-90),180)
        self.assertEqual(module["angular_distance_deg"](180,-180),0)
        self.assertAlmostEqual(module["angular_distance_deg"](179,-179),2)

    def test_fault_stays_on_world_side(self):
        pt=(0.,0.);w=1.
        self.assertEqual(applied_turn(True,1,(.095,0,0),pt,w),0.)
        self.assertEqual(applied_turn(True,1,(.095001,0,0),pt,w),w)
        self.assertEqual(applied_turn(True,2,(0.,0.,0),pt,w),w)
        self.assertEqual(applied_turn(False,1,(0.,0.,0),pt,w),w)
        with self.assertRaises(ValueError): core.Controller(core.load_scene("gate"),heading_check=True)
        with self.assertRaises(ValueError): core.run(lock_first_turn=True)
