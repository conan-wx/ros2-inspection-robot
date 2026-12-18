"""从正式命令重新生成三段轨迹与同一货物的量测回放，按列核对随库记录。"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
REF = ROOT / "试验结果/双占位"
SRC = ROOT / "程序源码/inspection_patrol"
CASES = (("一次改道","junction","double",1), ("二次改道","junction","double",2),
         ("窄门","gate","blocked",2))


def compare(a, b, label):
    if isinstance(a, dict) and isinstance(b, dict):
        if a.keys() != b.keys():
            raise ValueError(f"{label}: 字段不符")
        for key in a:
            compare(a[key], b[key], label+"/"+key)
    elif isinstance(a, list) and isinstance(b, list):
        if len(a) != len(b):
            raise ValueError(f"{label}: 长度不符")
        for i,(v,w) in enumerate(zip(a,b)):
            compare(v,w,f"{label}/{i}")
    elif type(a) in (int,float) and type(b) in (int,float):
        if not math.isclose(a,b,rel_tol=0,abs_tol=1.01e-6):
            raise ValueError(f"{label}: {a} != {b}")
    elif a != b:
        raise ValueError(f"{label}: {a} != {b}")


def paired(local, other, ros=False):
    load = lambda path: json.loads((path/"指标.json").read_text(encoding="utf8"))
    a,b = load(local),load(other)
    if ros and b.pop("runtime", None) != "ROS 2 Humble / rclpy":
        raise ValueError("拟核对目录不是 ROS 记录："+str(other))
    compare(a,b,str(other))
    filename = "轨迹.csv" if "case" in a else "观测.csv"
    with (local/filename).open(encoding="utf8", newline="") as f,(other/filename).open(encoding="utf8", newline="") as g:
        one,two = csv.reader(f),csv.reader(g)
        if next(one)!=next(two):
            raise ValueError("列名不同："+str(other))
        rows,refs = list(one),list(two)
    if len(rows)!=len(refs):
        raise ValueError("行数不同："+str(other))
    changes = 0
    for i,(r,s) in enumerate(zip(rows,refs)):
        if len(r)!=len(s):
            raise ValueError(f"{other} 第{i+1}行列数不同")
        for k,(x,y) in enumerate(zip(r,s)):
            if x == y:
                continue
            if not ros: raise ValueError(f"{other} 第{i+1}行第{k+1}列与复现记录不符")
            if k in {0,9,10}: raise ValueError(f"{other} 时间、检查点或状态不符")
            compare(float(x), float(y), f"{other} 第{i+1}行第{k+1}列")
            changes += 1
    return len(rows),changes


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--输出",type=Path,required=True)
    p.add_argument("--双节点",type=Path,help="三个同名工况目录，可用随库的 ROS双节点 或自跑数据")
    a=p.parse_args()
    dst=a.输出.resolve()
    if dst == REF or REF in dst.parents:
        p.error("输出不能覆盖随仓库发布的原始记录")
    env={**os.environ,"PYTHONPATH":str(SRC)}
    for name,mapid,case,n in CASES:
        repo=REF/"离线"/name
        local=dst/name
        subprocess.run([sys.executable,"-m","inspection_patrol.core","--map",mapid,"--case",case,
                        "--replan-on-block","--max-replans",str(n),"--output",str(local)],
                        env=env,check=True,stdout=subprocess.DEVNULL)
        count,_=paired(local,repo)
        print(f"{name}：复算 {count} 帧，与发布的离线记录相同。")
        if a.双节点:
            _,diff=paired(local,a.双节点/name,True)
            print(f"  ROS：对齐 {count} 帧；{diff} 个数值字段仅有末位差（≤1.01×10⁻⁶）。")
    local=dst/"单物重复观测"
    subprocess.run([sys.executable,"-m","inspection_patrol.reobserve","--output",str(local)],
                   env=env,check=True,stdout=subprocess.DEVNULL)
    count,_=paired(local,REF/"单物重复观测")
    print(f"单物重复观测：复算 {count} 次扫描。")


if __name__=="__main__":
    main()
