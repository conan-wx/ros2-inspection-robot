"""读取固定占道试验输出。场景来自地图，位姿和终态来自逐步记录。"""
import bisect
import csv
import json
import math
import os
from pathlib import Path

ROOT = Path(os.environ.get("PATROL_REPO", Path(__file__).resolve().parents[3])).resolve()
BASE = ROOT/"试验结果"/"固定占道"
MAPS = ROOT/"程序源码"/"inspection_patrol"/"inspection_patrol"
CASES = ("转运区原策略","转运区绕行","窄口绕行")
def load(name):
    d=BASE/name
    m=json.loads((d/"指标.json").read_text())
    sc=json.loads((MAPS/("gate.json" if name.startswith("窄口") else "transfer.json")).read_text())
    with (d/"轨迹.csv").open() as f: rows=list(csv.DictReader(f))
    for r in rows:
        for k in ("t","x","y","yaw","v","w","obstacle_x","obstacle_y","clearance","waypoint"):
            r[k]=float(r[k])
    assert len(rows)==m["steps"] and abs(rows[-1]["t"]-m["duration_s"])<1e-5
    assert all(b["t"]>a["t"] for a,b in zip(rows,rows[1:]))
    return sc,m,rows
def sample(bundle,t):
    sc,m,rows=bundle
    i=max(0,bisect.bisect_right(rows,t+1e-9,key=lambda x:x["t"])-1)
    a,b=rows[i],rows[min(i+1,len(rows)-1)]
    u=0 if a is b else max(0.,min(1.,(t-a["t"])/(b["t"]-a["t"])))
    r={**a,"x":a["x"]+u*(b["x"]-a["x"]),"y":a["y"]+u*(b["y"]-a["y"])}
    d=b["yaw"]-a["yaw"];r["yaw"]+=u*math.atan2(math.sin(d),math.cos(d))
    return i,r
def completed(m,t):
    return sum(z["time_s"]<=t+1e-7 for z in m.get("inspections",[]))
