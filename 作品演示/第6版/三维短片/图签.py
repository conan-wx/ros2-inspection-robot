"""在 Blender 原尺寸输出上添加时钟、章节和逐次运行读数。"""
import argparse,sys
from functools import lru_cache
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
here=Path(__file__).resolve().parent
sys.path[:0]=[str(here),str(here.parent/"原生仿真")]
from 镜头时间 import timeline,FRAME_COUNT
from 回放数据 import load,sample,completed,CASES
p=argparse.ArgumentParser(description=__doc__)
p.add_argument("frames",type=Path);p.add_argument("output",type=Path)
p.add_argument("--first",type=int,default=1);p.add_argument("--last",type=int,default=FRAME_COUNT)
a=p.parse_args();a.output.mkdir(parents=True,exist_ok=True)
bundles=[load(z) for z in CASES]
@lru_cache(maxsize=None)
def font(size,bold=False):
    weight="Bold" if bold else "Regular"
    return ImageFont.truetype(f"/usr/share/fonts/opentype/noto/NotoSansCJK-{weight}.ttc",size,index=2)
W,H=2560,1440
ink=(239,246,240); muted=(176,199,201); teal=(113,235,211); amber=(255,181,101);purple=(208,171,244)
shades=Image.new("RGBA",(W,H),(0,0,0,0))
d=ImageDraw.Draw(shades)
for y in range(220):
    d.line((0,y,W,y),fill=(5,17,23,round(210*(1-y/220)**1.35)))
for y in range(1110,H):
    d.line((0,y,W,y),fill=(5,17,23,round(236*min(1,(y-1110)/170))))
heads=("只等，不换路","把堵点放进地图","从货架东端绕过","窄口没有第二条路")
names=("转运区   /   原策略","转运区   /   开启绕行","转运区   /   开启绕行","窄口   /   开启绕行")
def tag(d,pos,value,size=32,col=ink,bold=False):
    d.text(pos,str(value),font=font(size,bold),fill=col,anchor="lt",stroke_width=0)
for n in range(a.first,a.last+1):
    shot,u,ix,t=timeline(n,bundles); sc,m,rows=bundles[ix];i,r=sample(bundles[ix],t);ev=next(iter(m.get("replans",[])),{}); count=completed(m,t)
    src=Image.open(a.frames/f"{n:04d}.jpg").convert("RGB")
    if src.size!=(W,H):raise ValueError((n,src.size))
    src.paste(shades,(0,0),shades); d=ImageDraw.Draw(src)
    tint=amber if shot in (0,3) else teal
    tag(d,(80,58),"巡检机器人   /   固定占道试验",33,ink,True)
    d.line((80,124,655,124),fill=muted,width=2)
    tag(d,(80,154),names[shot],29,muted)
    # 两行仪表外侧留出安全边距，读数不盖住前轮或路线。
    d.rounded_rectangle((2025,44,2484,164),radius=12,fill=(13,32,41),outline=(73,103,110),width=2)
    tag(d,(2056,70),"仿真时间",26,muted)
    tag(d,(2210,62),f"{t:05.1f} 秒",45,tint,True)
    tag(d,(2056,122),("原策略" if shot==0 else "重新规划") + f"    ·    已到 {count} / {len(sc['waypoints'])} 点",23,ink)
    if shot==0:
        copy="圆柱占住去一号点的通路。" if t<5 else ("小车留在原地，等障碍物让开。" if t<m['duration_s']-.02 else "等了 12 秒，任务结束。一个点也没到。")
    elif shot==1:
        copy="小车接近障碍物。" if t<ev['observation_start_s'] else ("停车观察，积累两秒扫描。" if t<ev['time_s'] else "橙角标圈出观测边界，紫线通向原来的一号点。")
    elif shot==2:
        copy="紫线是去一号点的备选路线。绿线是车已经走过的路。" if count==0 else ("一号点已到，继续按原顺序巡检。" if count<4 else f"四个点巡完。运动轨迹共 {m['distance_m']:.2f} 米。")
    else:
        copy="换一张地图：障碍物堵在两段墙之间。" if t<ev['time_s'] else ("没有可走的旁路，小车没有强行穿过窄口。" if t<m['duration_s']-.02 else "等待满 12 秒退出，四个点均未到达。")
    d.line((78,1207,78,1382),fill=tint,width=8)
    tag(d,(103,1210),f"0{shot+1}   /   04",29,tint,True)
    tag(d,(101,1255),heads[shot],67,ink,True)
    tag(d,(104,1355),copy,34,ink)
    tag(d,(2140,1348),"三维仿真轨迹重建",28,muted)
    src.save(a.output/f"{n:04d}.jpg",quality=95,subsampling=0)
