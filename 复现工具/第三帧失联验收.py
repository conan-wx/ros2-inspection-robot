"""在可起步的第三拍切断扫描；只有前两拍和零速度被记录，才通过。"""
import argparse
import csv
import json
import os
from pathlib import Path
import subprocess

ROOT=Path(__file__).resolve().parents[1]
REF=ROOT/"试验结果/行人折返"
def read(p):
    with (p/"轨迹.csv").open(encoding="utf8",newline="") as f:
        return list(csv.DictReader(f))

def check(folder):
    r=read(folder); base=read(REF/"ROS双节点/直接离开/三帧")
    m=json.loads((folder/"指标.json").read_text(encoding="utf8"))
    if len(r)!=50 or r[:49]!=base[:49]:
        raise ValueError("中断前应是同一场景的前 49 拍")
    if not (r[47]["clear_count"]=="1" and r[48]["clear_count"]=="2" and
            r[49]["state"]=="feedback_timeout" and r[49]["release_state"]=="no_feedback" and
            r[49]["corridor_hit"]=="-1" and r[49]["clear_count"]=="0"):
        raise ValueError("没有捕捉到第 3 拍真正缺少反馈的边界")
    if any(float(r[49][k])!=float(r[48][k]) for k in ("x","y","yaw")) or any(float(r[49][k])!=0. for k in ("v","w")):
        raise ValueError("中断后车体不能推进")
    expected=dict(case="walk_clear",map="junction",status="feedback_timeout",steps=50,duration_s=4.9,
                  last_valid_step=48, release_frames=3, release_events=[dict(event="stop",time_s=2.)],
                  held_pose=[3.,2.05,1.5707963],wait_s=2.9,waypoints_reached=0,
                  runtime="ROS 2 Humble / rclpy",feedback_deadline_s=3.)
    if any(m.get(k)!=v for k,v in expected.items()) or not m.get("time_without_feedback_wall_s",-1)>=3.:
        raise ValueError("超时汇总与最后有效速度/状态对不符")
    print(f"48 拍末确认两帧；第 49 拍未收到新扫描，车心 y=2.050 m。仿真 4.9 s，墙钟等待 {m['time_without_feedback_wall_s']:.3f} s。")

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--输出", type=Path, help="给出一个新目录则在已 source 的 Humble 环境额外实跑；不指定则复核随库证据")
    a=p.parse_args()
    if a.输出:
        out=a.输出.resolve()
        if out.exists() or out==REF or REF in out.parents: p.error("使用尚不存在的独立输出目录")
        if os.environ.get("ROS_DISTRO")!="humble": p.error("需要加载 Humble 及项目安装目录")
        env=os.environ.copy();env.pop("ROS_LOCALHOST_ONLY",None)
        env["FASTRTPS_DEFAULT_PROFILES_FILE"]=str(ROOT/"复现工具/同机共享内存.xml")
        # 故障注入后 world 以非零退出。是否通过由落盘的状态与轨迹决定。
        result=subprocess.run(["ros2","launch","inspection_patrol","patrol.launch.py","map_id:=junction",
                               "case:=walk_clear","clear_frames:=3","drop_scan_at_step:=49","feedback_deadline:=3.0",
                               "wall_period:=0.01","output:="+str(out)],env=env,timeout=100)
        if result.returncode not in (0,1): raise SystemExit(result.returncode)
    else: out=REF/"第三帧失联"
    check(out)

if __name__=="__main__":
    main()
