"""重算四种行人运动、两种起步策略；逐帧比对离线与 Humble 双节点记录。"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
REF = ROOT/"试验结果/行人折返"
SRC = ROOT/"程序源码/inspection_patrol"
CASES = (("直接离开","walk_clear"),("短暂折返","walk_return"),("持续占道","walk_stay"),("停在回程路上","walk_park"))
MODES = (("一帧",1),("三帧",3))
EXACT = ("t","waypoint","state","corridor_hit","clear_count","release_state")
TOL = 1.01e-6


def compare(a,b,ros):
    data = lambda p: json.loads((p/"指标.json").read_text(encoding="utf-8"))
    ma,mb = data(a),data(b)
    if ros and mb.pop("runtime",None) != "ROS 2 Humble / rclpy":
        raise ValueError(f"{b} 缺少 ROS 2 Humble 来源字段")
    if ma != mb:
        raise ValueError(f"{a} 与 {b} 指标或事件不同")
    def rows(p):
        with (p/"轨迹.csv").open(encoding="utf-8",newline="") as f:
            r=csv.DictReader(f)
            return tuple(r.fieldnames),list(r)
    ka,ra = rows(a); kb,rb = rows(b)
    if ka != kb or len(ra) != len(rb) or len(ra)!=ma["steps"]:
        raise ValueError(f"{b}：列名或帧数不符")
    changes = 0
    worst = 0.
    for i,(r,s) in enumerate(zip(ra,rb)):
        for k in ka:
            if not ros or k in EXACT:
                if r[k]!=s[k]: raise ValueError(f"{b}：第{i}拍 {k} 不同")
            else:
                x,y=float(r[k]),float(s[k])
                if not math.isclose(x,y,abs_tol=TOL,rel_tol=0.):
                    raise ValueError(f"{b}：第{i}拍 {k} 差值超过 {TOL}")
                worst = max(worst, abs(x-y))
                changes += int(r[k]!=s[k])
    return len(ra),changes,worst


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--输出", type=Path, required=True, help="写入复算结果；不得覆盖随库证据")
    where = p.add_mutually_exclusive_group()
    where.add_argument("--双节点", type=Path, help="与已有双节点输出对照；默认使用随库记录")
    where.add_argument("--录制双节点", action="store_true", help="在已 source 的 ROS Humble 环境用正式 launch 重跑八组")
    a=p.parse_args()
    out=a.输出.resolve()
    if out==REF or REF in out.parents or out in REF.parents:
        p.error("输出须使用独立目录")
    env={**os.environ,"PYTHONPATH":str(SRC)}
    ros_env=os.environ.copy()
    ros_env.pop("ROS_LOCALHOST_ONLY",None)
    ros_env["FASTRTPS_DEFAULT_PROFILES_FILE"]=str(ROOT/"复现工具/同机共享内存.xml")
    if a.录制双节点 and ros_env.get("ROS_DISTRO")!="humble":
        p.error("需要 source Humble 与本项目 install/setup.bash")
    for label,key in CASES:
        for mode,n in MODES:
            suffix=Path(label,mode)
            offline=out/"离线"/suffix
            ros=(out/"ROS双节点" if a.录制双节点 else (a.双节点 or REF/"ROS双节点"))/suffix
            subprocess.run([sys.executable,"-m","inspection_patrol.core","--case",key,"--map","junction",
                            "--clear-frames",str(n),"--output",str(offline)],env=env,check=True,stdout=subprocess.DEVNULL)
            compare(offline,REF/"离线"/suffix,False)
            if a.录制双节点:
                # 用新目录验证，不能让上轮 CSV 在子进程失败后假装本轮结果。
                if ros.exists(): p.error(f"双节点输出目录已存在，另指定 --输出：{ros}")
                subprocess.run(["ros2","launch","inspection_patrol","patrol.launch.py","map_id:=junction",
                                "case:="+key,"clear_frames:="+str(n),"wall_period:=0.01","output:="+str(ros)],
                               check=True,env=ros_env,timeout=180)
            count,diff,worst=compare(offline,ros,True)
            print(f"{label} / {mode}：{count} 帧；数值文本末位差 {diff} 处，最大绝对差 {worst:.8g}。")


if __name__=="__main__":
    main()
