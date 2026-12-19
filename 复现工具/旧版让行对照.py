"""把同一行人运动交给第7版控制器；速度由原程序自行计算，不回灌第8版指令或位姿。"""
import argparse
import csv
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("旧版目录", type=Path, help="第7版独立检出目录")
    args=parser.parse_args()
    source=args.旧版目录.resolve()/"程序源码/inspection_patrol"
    if not (source/"inspection_patrol/core.py").is_file() or source==(ROOT/"程序源码/inspection_patrol").resolve():
        parser.error("需要独立检出的第7版源码")
    sys.path.insert(0,str(source))
    from inspection_patrol import core
    for label in ("直接离开","短暂折返","持续占道","停在回程路上"):
        folder=ROOT/"试验结果/行人折返/离线"/label/"一帧"
        with (folder/"轨迹.csv").open(encoding="utf-8",newline="") as f: rows=list(csv.DictReader(f))
        sc=core.load_scene("junction")
        c=core.Controller(core.nav_map(sc)); pose=tuple(sc["start"])
        for k,r in enumerate(rows):
            t=k*core.DT; obs=(float(r["obstacle_x"]),float(r["obstacle_y"]))
            if abs(float(r["t"])-t)>1e-9: raise ValueError(f"{label}:{k} 时钟")
            # 只回放外部行人的圆心。第7版由本拍自己的位姿产生激光并将自身指令积分。
            wp=min(c.wp+1,len(sc["waypoints"]))
            gap=core.body_gap(*pose[:2],obs,sc)
            v,w=c.step(t,pose,core.scan(pose,obs,sc))
            vec=(*pose,v,w,gap)
            if (wp!=int(r["waypoint"]) or c.state!=r["state"] or
                any(not math.isclose(x,float(r[col]),abs_tol=5.1e-7,rel_tol=0.) for x,col in zip(vec,("x","y","yaw","v","w","clearance")))):
                raise ValueError(f"{label}:{k} 原版控制器与一帧组不同")
            pose=core.advance(pose,v,w)
        if c.state not in core.TERMINAL: raise ValueError(f"{label} 未结束")
        print(f"{label}：第7版 {len(rows)} 拍，自行积分的位姿、速度、检查点、状态和净距一致。")

if __name__=="__main__":
    main()
