"""将中文分镜说明和记录量叠到 Blender 的 2560×1440 帧上。"""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve()
ROOT = HERE.parents[3]
DATA = ROOT / "试验结果/转运区/ROS双节点"
W,H=2560,1440
FONT_DIR="/usr/share/fonts/opentype/noto"
marks=(0,4.5,8.5,15.5,20.5,25)
labels=(
    ("巡检机器人  ·  第五版", "绕过两排货架", "一套巡检程序，读取两张地图"),
    ("底盘结构示意", "车轮带动底盘，雷达负责看路", "从地图规划路线，再根据扫描避让"),
    ("转运区  ·  横穿试验", "通道被占，先停车", "障碍离开后，沿原路线恢复巡检"),
    ("转运区  ·  同一次横穿试验", "绕过货架，依次停靠", "只画已走过的路线"),
    ("转运区  ·  另一次持续占道试验", "等满 12 秒，退出任务", "障碍一直占道，不派发下一段路线"),
)
INK="#f0f8ff"; MUTED="#bed0e1"; CYAN="#65eacb"; TEAL="#a4e5ff"; AMBER="#ffa35e"
FONTS={}
def font(s,b=False):
    k=(s,b)
    if k not in FONTS:
        name="Bold" if b else "Regular"
        FONTS[k]=ImageFont.truetype(f"{FONT_DIR}/NotoSansCJK-{name}.ttc",s,index=2)
    return FONTS[k]

def read(folder):
    with (folder/"轨迹.csv").open(encoding="utf-8") as f:
        rows=list(csv.DictReader(f))
    for r in rows:
        r["t"],r["v"]=float(r["t"]),float(r["v"])
    return rows,json.loads((folder/"指标.json").read_text())

cross, cr=read(DATA/"巡检")
blocked, bl=read(DATA/"持续占道")
BASE={}

def rgba(rgb,a):
    return (*[int(rgb[k:k+2],16) for k in (1,3,5)],a)

def tx(d,x,y,word,size,fill=INK,b=False,anchor="la"):
    d.text((x,y),word,font=font(size,b),fill=fill,anchor=anchor)

def band(base, upper):
    height = 350 if upper else 220
    mask = Image.new("L",(1,height))
    for y in range(height):
        x = (y if upper else height-1-y)/(height-1)
        mask.putpixel((0,y),round(216*(1-x)**1.42))
    v=Image.new("RGBA",(W,height),(8,14,23))
    v.putalpha(mask.resize((W,height)))
    base.alpha_composite(v,(0,0 if upper else H-height))

def panel(d,x,y,w,h):
    d.rounded_rectangle((x,y,x+w,y+h),radius=18,fill=(9,20,30,230),outline=(116,187,200,155),width=2)

def base(shot):
    if shot not in BASE:
        im=Image.new("RGBA",(W,H))
        band(im,True);band(im,False)
        d=ImageDraw.Draw(im)
        d.rounded_rectangle((94,95,109,158),radius=6,fill=AMBER if shot==4 else CYAN)
        label,title,details=labels[shot]
        tx(d,129,82,label,31,AMBER if shot==4 else CYAN,True)
        tx(d,123,132,title,78 if shot==0 else 59,INK,True)
        tx(d,128,251 if shot==0 else 215,details,32,MUTED)
        tx(d,2465,103,f"{shot+1:02d} / 05",27,MUTED,anchor="ra")
        if shot==0:
            tx(d,125,1299,"仓库区",39,INK,True);tx(d,126,1352,"12 × 8 米 · 三组货架",25,MUTED)
            tx(d,2440,1299,"转运区",39,INK,True,anchor="ra");tx(d,2440,1352,"10 × 9 米 · 两排错位货架",25,MUTED,anchor="ra")
        if shot==1:
            tx(d,125,1304,"双轮差速   /   车载激光",33,INK,True)
            tx(d,125,1350,"比例和外形为结构示意",24,MUTED)
        if shot==2:
            tx(d,125,1304,"圆柱表示横穿的模拟障碍物",34,INK,True)
            tx(d,125,1350,"蓝线：由这一时刻的车身和障碍物位姿重算的部分激光束",23,MUTED)
        if shot==3:
            tx(d,125,1304,"亮环表示该检查点已完成停靠",34,INK,True)
            tx(d,125,1350,"实际 ROS 2 Humble 双节点记录",24,MUTED)
        if shot==4:
            tx(d,125,1304,"持续占道 · 单独重跑",34,INK,True)
            tx(d,125,1350,"小车在原处等待，无一次检查点到达",24,MUTED)
        BASE[shot]=im
    return BASE[shot].copy()

def status_rail(d,seq,total,t,end,title,sub,shot):
    x,y,w,h=1782,235,677,237
    panel(d,x,y,w,h)
    tx(d,x+28,y+15,title,32,AMBER if shot==4 else CYAN,True)
    tx(d,x+30,y+76,sub,23,MUTED)
    tx(d,x+w-30,y+14,f"{t:04.1f} 秒",33,INK,True,anchor="ra")
    left,right,top,bottom=x+32,x+w-32,y+124,y+208
    scale=(right-left)/end
    d.line((left,bottom,right,bottom),fill=(128,170,183,120),width=2)
    for part in (.25,.5,.75):
        sx=left+(right-left)*part
        d.line((sx,top,sx,bottom),fill=(92,133,152,90),width=2)
    if seq is not None:
        coords=[(left+r["t"]*scale,bottom-max(0,min(r["v"],.62))/.62*(bottom-top))
                for r in seq if r["t"]<=end]
        d.line(coords,fill=(111,164,182,140),width=3)
        past=[c for c,r in zip(coords,seq) if r["t"]<=t]
        if len(past)>1:d.line(past,fill=AMBER if shot==4 else CYAN,width=5)
    else:
        for event in total["inspections"]:
            sx=left+event["time_s"]*scale
            d.ellipse((sx-6,bottom-6,sx+6,bottom+6),fill=CYAN if t>=event["time_s"] else MUTED)
    sx=left+min(t,end)*scale
    d.line((sx,top,sx,bottom),fill=INK,width=3)

def frame(f):
    t=(f-1)/24
    shot=bisect.bisect_right(marks,t)-1
    u=(t-marks[shot])/(marks[shot+1]-marks[shot])
    im=base(shot)
    d=ImageDraw.Draw(im)
    if shot==2:
        ts=.55+(9.2-.55)*u
        r=cross[bisect.bisect_right(cross,ts,key=lambda r:r["t"])-1]
        title="暂停让行" if r["state"]=="yield" else ("恢复行驶" if ts>=5.8 else "接近交叉口")
        status_rail(d,cross,cr,ts,9.3,title,"线速度 0–0.62 米/秒  ·  仿真时间",2)
    elif shot==3:
        ts=9.2+(cr["duration_s"]-9.2)*min(1,1.12*u)
        n=sum(ts>=event["time_s"] for event in cr["inspections"])
        status_rail(d,None,cr,ts,cr["duration_s"],f"检查点 {n} / 4","检查点到达时刻  ·  仿真时间",3)
        if n==4:
            tx(d,2439,1298,"58.3 秒完成",35,CYAN,True,anchor="ra")
            tx(d,2439,1350,"全程采样最小净距 0.235 米",24,MUTED,anchor="ra")
    elif shot==4:
        ts=bl["duration_s"]*min(1,1.21*u)
        r=blocked[bisect.bisect_right(blocked,ts,key=lambda r:r["t"])-1]
        title="本次巡检结束" if r["state"]=="blocked" else ("原地等待" if r["state"]=="yield" else "驶向通道")
        status_rail(d,blocked,bl,ts,bl["duration_s"],title,"线速度 0–0.62 米/秒  ·  仿真时间",4)
        if r["state"]=="blocked":
            tx(d,2439,1298,"13.2 秒退出",35,AMBER,True,anchor="ra")
            tx(d,2439,1350,"累计等待 12.0 秒",24,MUTED,anchor="ra")
    return im

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("frames",type=Path);p.add_argument("out",type=Path)
    p.add_argument("--only",type=int,nargs="+")
    a=p.parse_args()
    a.out.mkdir(parents=True,exist_ok=True)
    for f in a.only or range(1,601):
        with Image.open(a.frames/f"{f:04}.jpg") as raw:
            if raw.size != (W,H):
                raise ValueError(f"{f}: {raw.size} 不是原生分辨率")
            merged=Image.alpha_composite(raw.convert("RGBA"),frame(f)).convert("RGB")
        merged.save(a.out/f"{f:04}.jpg",quality=92,subsampling=0)
if __name__=="__main__":
    main()
