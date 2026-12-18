"""让第 6 版原控制器自行开车；双障碍场地、激光与初始位姿使用第 7 版的世界。"""
import argparse
import csv
import importlib
import importlib.util
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"程序源码/inspection_patrol"))
from inspection_patrol.core import DT, load_scene, nav_map, world_obstacles, world_scan


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("旧版目录", type=Path, help="包含第 6 版 程序源码 目录的独立检出目录")
    a=p.parse_args()
    folder=a.旧版目录.resolve()/"程序源码/inspection_patrol/inspection_patrol"
    label="inspection_original"
    spec=importlib.util.spec_from_file_location(label, folder/"__init__.py",
                                                submodule_search_locations=[str(folder)])
    pkg=importlib.util.module_from_spec(spec)
    sys.modules[label]=pkg
    spec.loader.exec_module(pkg)
    v6=importlib.import_module(label+".core")
    scene=load_scene("junction")
    c=v6.Controller(nav_map(scene), replan_on_block=True)
    pose=tuple(scene["start"])
    source=ROOT/"试验结果/双占位/离线/一次改道/轨迹.csv"
    with source.open(encoding="utf-8", newline="") as f:
        rows=list(csv.DictReader(f))
    for i,row in enumerate(rows):
        t=i*DT
        obs=world_obstacles(t,"double",scene)
        v,w=c.step(t,pose,world_scan(pose,obs,scene))
        for key,value,places in zip(("x","y","yaw","v","w"),(*pose,v,w),(7,7,7,6,6)):
            if round(value,places)!=float(row[key]):
                raise ValueError(f"{t:.1f} 秒：{key} 与原控制器不符")
        if c.state != row["state"] or int(row["waypoint"]) != c.wp+1:
            raise ValueError(f"{t:.1f} 秒：状态或目标编号不符")
        if c.state in v6.TERMINAL and i != len(rows)-1:
            raise ValueError("原控制器提前结束")
        pose=v6.advance(pose,v,w)
    if c.state != "blocked" or not math.isclose(t,20.5) or c.arrivals:
        raise ValueError("终止条件或到点数不符")
    print(f"原控制器闭环跑完 {len(rows)} 帧，{t:.1f} 秒停车；位姿、速度、目标及状态逐帧一致。")


if __name__=="__main__":
    main()
