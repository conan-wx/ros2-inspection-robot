import csv
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"程序源码/inspection_patrol"))
from inspection_patrol.transport import ScanOffers, Trace


class ScanTransportTest(unittest.TestCase):
    def test_default_does_not_drop_or_duplicate(self):
        s=ScanOffers()
        self.assertEqual([s.offer(k) for k in (0,0,1,2,2)],[(1,1,"sent"),(2,1,"sent"),(1,1,"sent"),(1,1,"sent"),(2,1,"sent")])

    def test_hold_zero_first_and_multiple(self):
        for n in range(18):
            for extra in (False, True):
                s=ScanOffers(49,n,extra)
                self.assertEqual(s.offer(48)[1],1)
                vals=[s.offer(49) for _ in range(n+3)]
                self.assertEqual([r[1] for r in vals],[0]*n+[1+extra,1,1])
                self.assertEqual(vals[0][0],1)
                self.assertEqual(s.offer(50),(1,1,"sent"))

    def test_permanent_never_recovers(self):
        s=ScanOffers()
        for k in (0,48,49,49,49,50):
            self.assertEqual(s.offer(k,49)[1], int(k<49))

    def test_bad_config(self):
        for args in ((-2,0,False),(-1,1,False),(-1,0,True),(49,-1,False)):
            with self.assertRaises(ValueError): ScanOffers(*args)

    def test_trace_exclusive_and_two_clocks(self):
        with TemporaryDirectory() as d:
            t=Trace(d,"传输.csv")
            t.add("offer",49,4900000000,offer=1,detail="held")
            t.add("offer",49,4900000000,offer=2,detail="sent")
            t.close();t.close()
            with self.assertRaises(FileExistsError):Trace(d,"传输.csv")
            with (Path(d)/"传输.csv").open() as f:
                first,second=list(csv.DictReader(f))
            self.assertEqual(first["stamp_ns"],second["stamp_ns"])
            self.assertLessEqual(int(first["wall_ns"]),int(second["wall_ns"]))
