"""复算签收时的角度与连续停留；--录制 从零录制三组离线和三组 ROS 双节点试验。"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
DATA=ROOT/"试验结果/定向签收"
sys.path.insert(0,str(ROOT/"程序源码/inspection_patrol"))
from inspection_patrol import core, 定向
CASES={"仅到位":(False,False),"到位并对准":(True,False),"首点转向卡住":(True,True)}

def require(ok, reason):
    if not ok:
        raise ValueError(reason)

def read(path):
    with path.open(encoding="utf8",newline="") as f:
        return list(csv.DictReader(f))

def dump(path,value):
    path.write_text(json.dumps(value,ensure_ascii=False,indent=2)+"\n",encoding="utf8")

def angular_distance_deg(measured,recorded):
    return abs((measured-recorded+180)%360-180)

def score(p,case):
    rows=read(p/"航向.csv"); track=read(p/"轨迹.csv")
    rep=json.loads((p/"指标.json").read_text(encoding="utf8"))
    conf=json.loads((ROOT/"程序源码/inspection_patrol/inspection_patrol/scene.json").read_text(encoding="utf8"))
    require(rows and len(rows)==len(track)==rep["steps"],"记录数不一致")
    since=None; enter=None; last_wp=0; count=0; marks=[]; times={}
    for k,(r,tr) in enumerate(zip(rows,track)):
        wp=int(r["waypoint"]);t=float(r["t"]);yaw=float(r["yaw"])
        actual=float(r["applied_w"]); cmd=float(r["cmd_w"])
        v=float(r["cmd_v"]); av=float(r["applied_v"])
        gx,gy=conf["waypoints"][wp-1]; target=conf["inspection_headings_deg"][wp-1]
        err=(target-math.degrees(yaw)+180)%360-180
        distance=math.hypot(float(r["x"])-gx,float(r["y"])-gy)
        require(float(r["target_deg"])==target and float(r["target_x"])==gx and float(r["target_y"])==gy,"地图目标不符")
        require(angular_distance_deg(err,float(r["error_deg"]))<1e-6 and abs(distance-float(r["position_error_m"]))<1e-7,"独立回算误差不符")
        require(round(t*10)==k and abs(t-k*0.1)<1e-6 and float(tr["t"])==t and tr["state"]==r["state"],"时刻或状态不符")
        require(max(abs(float(r[q])-float(tr[q])) for q in ("x","y","yaw"))<1e-6 and abs(av-float(tr["v"]))<1e-6 and abs(actual-float(tr["w"]))<1e-6,"车体记录不一致")
        if wp!=last_wp:
            since=enter=None
        last_wp=wp; inside=distance<=0.095+1e-10
        if inside and enter is None: enter=k
        if not inside: enter=None
        qualified=inside and abs(err)<=5+1e-7
        if qualified:
            if since is None: since=k
        else:
            since=None
        held=(k-since)*0.1 if since is not None else 0.
        if case!="仅到位":
            require(abs(float(r["qualified_s"])-held)<1e-6,"独立回算连续合格时间不符")
            if inside: require(v==av==0,"到点后仍在平移")
            if qualified: require(cmd==0,"航向带内没有停转")
        if case=="首点转向卡住" and inside:
            require(actual==0,"锁住后出现实际角速度")
        else:
            require(abs(cmd-actual)<1e-8 and abs(v-av)<1e-8,"指令与执行意外不同")
        if r["state"]=="align":
            require(cmd*err>0,"转向不是最短方向")
            times[wp]=times.get(wp,0)+1
        if int(r["signed"]):
            require(inside and (case=="仅到位" or held>=0.8-1e-9),"不满足地点/停留判据即签收")
            count+=int(qualified and held>=0.8-1e-9)
            marks.append({"点号":wp,"签收_s":t,"入圈_s":round(enter*0.1,1),"签收位置误差_m":round(distance,6),
                          "签收航向误差_deg":round(err,5),"连续合格_s":round(held,1),"原地转向指令_s":round(times.get(wp,0)*0.1,1)})
    require(len(marks)==rep["waypoints_reached"] and [m["点号"] for m in marks]==list(range(1,len(marks)+1))
            and [(d["点号"],d["签收_s"]) for d in marks]==[(d["id"],d["time_s"]) for d in rep["inspections"]],"签收清单不符")
    require(float(rows[-1]["cmd_v"])==float(rows[-1]["cmd_w"])==0,"末指令不是零")
    if case=="首点转向卡住":
        require(rep["status"]=="alignment_timeout" and not marks and enter is not None and k-enter==80 and
                len({(r["x"],r["y"],r["yaw"]) for r in rows[enter:]})==1 and any(float(r["cmd_w"]) for r in rows[enter:]),
                "转向卡住反例不合格")
    else:
        require(rep["status"]=="complete" and len(marks)==4,"未完成四点")
        if case=="到位并对准": require(count==4,"定向签收不完整")
    return {"终态":rep["status"],"仿真用时_s":rep["duration_s"],"完成巡检点":len(marks),"签收瞬间位置与航向合规数":sum(abs(m["签收航向误差_deg"])<=5 for m in marks),
            "同时满足位置朝向及停留的签收":count,
            "圈内对准转向指令总_s":round(sum(times.values())*0.1,1),"各点":marks}

def check(base):
    summary={}
    for case in CASES:
        left=base/"离线"/case; right=base/"ROS双节点"/case
        a,b=score(left,case),score(right,case)
        require(a==b,"两种实现评分不一致")
        rel=read(left/"航向.csv"); ros=read(right/"航向.csv")
        require(len(rel)==len(ros),"离线与ROS轨迹长度不同")
        for r,s in zip(rel,ros):
            for k in r:
                if r[k]!=s[k]:
                    if k in ("state","signed","waypoint"): raise ValueError("离线与ROS标记不同："+k)
                    diff=abs(float(r[k])-float(s[k]))
                    if k=="error_deg": diff=math.radians(diff)
                    require(diff<1e-6,"离线与ROS记录差异超限："+k)
        summary[case]=b
    orig=ROOT/"试验结果/无横穿/轨迹.csv"
    require((base/"离线/仅到位/轨迹.csv").read_bytes()==orig.read_bytes(),"关掉选项后改变公开默认轨迹")
    return summary

def record(base):
    if os.environ.get("ROS_DISTRO")!="humble": raise SystemExit("请先加载 Humble 和本次构建的 install/setup.bash")
    base.mkdir(parents=True,exist_ok=False)
    for n,(check_on,lock) in CASES.items():
        d=base/"离线"/n; d.mkdir(parents=True)
        h=[]; track,metric=core.run("empty",heading_check=check_on,lock_first_turn=lock,heading_rows=h)
        定向.save(d/"航向.csv",h)
        with (d/"轨迹.csv").open("w",newline="",encoding="utf8") as f:
            w=csv.writer(f,lineterminator="\n"); w.writerow(core.fields("empty")); w.writerows(track)
        dump(d/"指标.json",metric)
        d=base/"ROS双节点"/n; d.mkdir(parents=True)
        env={**os.environ,"FASTRTPS_DEFAULT_PROFILES_FILE":str(ROOT/"复现工具/同机共享内存.xml")}
        env.pop("ROS_LOCALHOST_ONLY",None)
        result=subprocess.run(["ros2","launch","inspection_patrol","patrol.launch.py","namespace:=/inspection/v10",
            "map_id:=warehouse","case:=empty","wall_period:=0.012","output:="+str(d),"record_heading:=true",
            "heading_check:="+str(check_on).lower(),"lock_first_turn:="+str(lock).lower()],
            env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=120)
        if not (d/"指标.json").exists() or result.returncode not in (0,1):
            raise RuntimeError(f"{n} 未写出 ROS 结果：{result.stdout[-3000:]}")

def main():
    p=argparse.ArgumentParser(description=__doc__)
    mode=p.add_mutually_exclusive_group()
    mode.add_argument("--录制",type=Path,help="输出到尚不存在的外部目录")
    mode.add_argument("--核对目录",type=Path,help="核对已有录次")
    a=p.parse_args()
    base=(a.录制 or a.核对目录 or DATA).resolve()
    if a.录制:
        if base==ROOT or ROOT in base.parents or base in ROOT.parents:
            p.error("录制必须使用仓库外尚不存在的新目录")
        record(base)
    result=check(base)
    if a.录制: dump(base/"逐站评分.json",result)
    else: require(result==json.loads((base/"逐站评分.json").read_text(encoding="utf8")),"摘要与实录不符")
    print(json.dumps(result,ensure_ascii=False,indent=2))

if __name__=="__main__": main()
