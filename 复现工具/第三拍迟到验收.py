"""核对随库试验；--录制 在已加载的 Humble 环境从零运行五个独立世界。"""
import argparse
import concurrent.futures
import csv
import hashlib
import json
import os
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]
ARCHIVE = ROOT / "试验结果/第三拍迟到"
REF = ROOT / "试验结果/行人折返"
OLD = REF / "ROS双节点/直接离开/三帧"
TRIALS = {
    "正常发送": [], "暂扣后补到": ["hold_scan_step:=49","hold_scan_offers:=8","repeat_release:=true"],
    "永久缺测": ["drop_scan_at_step:=49"],
}
PAIR = ("同域并行/甲暂扣后补到", "同域并行/乙正常发送")


def rows(path):
    with path.open(encoding="utf8",newline="") as f:
        return list(csv.DictReader(f))


def need(ok, why):
    if not ok:
        raise ValueError(why)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def summarise(folder, kind):
    track = rows(folder/"轨迹.csv")
    m = json.loads((folder/"指标.json").read_text(encoding="utf8"))
    world, nav = [rows(folder/f) for f in ("传输.csv","导航.csv")]
    # 两个进程的 wall_ns 是同一主机的单调时钟；各自的 elapsed 原点不同。
    for log in (world,nav):
        need(all(int(a["wall_ns"])<=int(b["wall_ns"]) for a,b in zip(log,log[1:])),"本进程记录时序反转")
    sim_stamp=4900000000
    w = [r for r in world if int(r["step"])==49]
    n = [r for r in nav if int(r["stamp_ns"])==sim_stamp]
    target = lambda ev:[r for r in w if r["event"]==ev and int(r["stamp_ns"])==sim_stamp]
    offered,published,applied=map(target,("offer","scan_published","apply"))
    entered=[r for r in n if r["event"]=="controller_step"]
    arrivals=[r for r in n if r["event"]=="scan_arrival"]
    need(offered and all(r["x"]=="3.0" and r["y"]=="2.05" and r["yaw"]=="1.5707963" and
                         r["last_clear_count"]=="2" and r["last_paired_step"]=="48" for r in offered),
         "第49拍等待中的位置或上一拍计数被改变")
    for log, ev in ((world,"apply"),(nav,"controller_step")):
        stamps=[int(r["stamp_ns"]) for r in log if r["event"]==ev]
        need(stamps==list(range(0,len(stamps)*100000000,100000000)),"已配对/已计算拍必须连续且无重复")
    need([int(r["offer"]) for r in offered]==list(range(1,len(offered)+1)), "第49拍发布机会不连续")
    need(all(int(r["stamp_ns"])==sim_stamp for r in offered+published),"第49拍发送了其他时间戳")
    need(all(r["cmd_match"]=="0" and r["status_match"]=="0" for r in offered if r["detail"] in ("held","permanent")), "没有扫描时不应已有同拍反馈")
    start=int(offered[0]["wall_ns"])
    ms=lambda r:round((int(r["wall_ns"])-start)/1e6,3)
    out = {"目标拍":49,"仿真时刻_s":4.9,"发布机会总数":len(offered),
           "发出扫描份数":len(published),"导航收到扫描份数":len(arrivals),
           "导航计算次数":len(entered),"世界应用次数":len(applied),
           "接收为缓存响应的扫描份数":sum(r["detail"]=="cached" for r in arrivals),
           "上一已配对拍净空数":2,"等待位置_m":[3.,2.05],"状态":m["status"],
           "完成巡检点":m["waypoints_reached"],"完整轨迹SHA256":digest(folder/"轨迹.csv")}
    if kind=="永久缺测":
        need(all(r["detail"]=="permanent" for r in offered) and not (published or applied or entered or arrivals),
             "永久缺测意外收到第49拍闭环")
        timeout=target("timeout")
        need(len(timeout)==1 and timeout[0]["last_clear_count"]=="2" and timeout[0]["last_paired_step"]=="48", "缺测终态")
        need(m["status"]=="feedback_timeout" and m["last_valid_step"]==48 and m["wait_s"]==2.9 and
             m["time_without_feedback_wall_s"]>=m["feedback_deadline_s"] and m["waypoints_reached"]==0 and
             m["held_pose"]==[3.,2.05,1.5707963],"永久故障必须按墙钟超时，时间不能推进")
        need(digest(folder/"轨迹.csv")==digest(REF/"第三帧失联/轨迹.csv"),"永久故障与V8不同")
        out["首机会至超时_ms"]=ms(timeout[0])
    else:
        need(len(applied)==len(entered)==1 and applied[0]["cmd_match"]==applied[0]["status_match"]=="1" and
             applied[0]["paired_clear_count"]==entered[0]["paired_clear_count"]=="3" and
             int(applied[0]["stamp_ns"])==sim_stamp and float(applied[0]["v"])>0., "不能在反馈未齐时起步")
        need(m==json.loads((OLD/"指标.json").read_text()) and digest(folder/"轨迹.csv")==digest(OLD/"轨迹.csv"),"轨迹或指标不等于旧版成功组")
        need(len(published)>=1 and len(arrivals)>=1 and track[49]["clear_count"]=="3" and track[50]["y"]!=track[49]["y"],"缺有效扫描或应用后位姿没有推进")
        # 两个匹配位描述世界缓存，不代表这行传入的旧包本身匹配，必须单独核时间戳。
        for channel in ("cmd_arrival","status_arrival"):
            need(any(int(r["wall_ns"])<=int(applied[0]["wall_ns"]) for r in target(channel)),
                 "执行前没有相应时间戳的速度/状态回调")
        if kind=="暂扣后补到":
            need(len(offered)>=9 and [r["detail"] for r in offered[:8]]==["held"]*8 and
                 offered[8]["detail"]=="release_duplicate" and all(int(r["offer"])>=9 for r in published) and
                 [r["detail"] for r in published if r["offer"]=="9"]==["first_copy","extra_copy"] and len(arrivals)>=2,
                 "8次暂扣与同戳副本未被观察到")
        else:
            need(all(r["detail"]=="sent" for r in offered),"基准组不应暂扣")
        out["首次发出_ms"]=ms(published[0]); out["同拍应用_ms"]=ms(applied[0])
    return out


def check(base):
    summary={name:summarise(base/name,name) for name in TRIALS}
    for name,kind in zip(PAIR,("暂扣后补到","正常发送")):
        summary[name]=summarise(base/name,kind)
        need(digest(base/name/"轨迹.csv")==digest(base/kind/"轨迹.csv"),"并行世界与各自单独运行轨迹不一致")
    pair=json.loads((base/"并行运行.json").read_text(encoding="utf8"))
    spans=[]
    for name in PAIR:
        w=rows(base/name/"传输.csv")
        spans.append((int(w[0]["wall_ns"]),int(w[-1]["wall_ns"])))
    overlap=[max(l for l,h in spans),min(h for l,h in spans)]
    need(overlap[0]<overlap[1] and pair["两个世界记录的共同墙钟区间_ns"]==overlap and
         pair["命名空间"]==["/inspection/v9_a","/inspection/v9_b"],"没有记录同域两组同时执行")
    return summary


def record(base):
    if os.environ.get("ROS_DISTRO")!="humble": raise SystemExit("请加载 ROS 2 Humble 和本项目的 install/setup.bash")
    base.mkdir(parents=True,exist_ok=False)
    env={**os.environ,"FASTRTPS_DEFAULT_PROFILES_FILE":str(ROOT/"复现工具/同机共享内存.xml")}
    env.pop("ROS_LOCALHOST_ONLY",None)
    def run(label,kind,ns):
        p=base/label
        p.mkdir(parents=True)
        cmd=["ros2","launch","inspection_patrol","patrol.launch.py","namespace:="+ns,"map_id:=junction",
             "case:=walk_clear","clear_frames:=3","wall_period:=0.015","feedback_deadline:=3.0",
             "trace_transport:=true","output:="+str(p),*TRIALS[kind]]
        proc=subprocess.run(cmd,env=env,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,timeout=120)
        if not (p/"指标.json").exists() or proc.returncode not in (0,1):
            raise RuntimeError(f"{label} 启动失败，退出码 {proc.returncode}:\n{proc.stdout[-4000:]}")
        return ns
    for i,k in enumerate(TRIALS):
        run(k,k,"/inspection/v9_s"+str(i))
    with concurrent.futures.ThreadPoolExecutor(max_workers=2) as ex:
        a=ex.submit(run,PAIR[0],"暂扣后补到","/inspection/v9_a")
        b=ex.submit(run,PAIR[1],"正常发送","/inspection/v9_b")
        a.result(); b.result()
    lohi=[]
    for name in PAIR:
        w=rows(base/name/"传输.csv")
        lohi.append((int(w[0]["wall_ns"]),int(w[-1]["wall_ns"])))
    need(max(l for l,h in lohi)<min(h for l,h in lohi),"两次 launch 没有共同运行时段")
    (base/"并行运行.json").write_text(json.dumps({"DDS域":int(os.environ.get("ROS_DOMAIN_ID","0")),
        "命名空间":["/inspection/v9_a","/inspection/v9_b"],"两个世界记录的共同墙钟区间_ns":[max(l for l,h in lohi),min(h for l,h in lohi)],
        "说明":"各自仿真独立世界；两条轨迹不表示多车避碰。"},ensure_ascii=False,indent=2)+"\n")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    g=p.add_mutually_exclusive_group()
    g.add_argument("--录制",type=Path,help="从零实跑，目录必须尚不存在")
    g.add_argument("--核对目录",type=Path,help="读取其他录次，不改写")
    a=p.parse_args()
    base=(a.录制 or a.核对目录 or ARCHIVE).resolve()
    if a.录制:
        if base==ROOT or ROOT in base.parents or base in ROOT.parents:p.error("请将外部新目录用于录制")
        record(base)
    summary=check(base)
    if a.录制:(base/"逐组统计.json").write_text(json.dumps(summary,indent=2,ensure_ascii=False)+"\n")
    else:
        saved=json.loads((base/"逐组统计.json").read_text())
        need(summary==saved,"归档摘要与事件记录不一致")
    print(json.dumps(summary,indent=2,ensure_ascii=False))

if __name__=="__main__":main()
