"""投影标注锚在占道物顶面，只在进入镜头后出现；图片没有二次缩放。"""
import argparse,json,sys,math
from functools import lru_cache
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
here=Path(__file__).resolve().parent;sys.path[:0]=[str(here),str(here.parent/'原生仿真')]
from 跟拍时间 import frame_at,COUNT,FPS
from 轨迹读数 import load,sample,events
p=argparse.ArgumentParser();p.add_argument('raw',type=Path);p.add_argument('projection',type=Path);p.add_argument('out',type=Path)
p.add_argument('--first',type=int,default=1);p.add_argument('--last',type=int,default=COUNT)
a=p.parse_args();proj=json.loads(a.projection.read_text());a.out.mkdir(parents=True,exist_ok=True)
@lru_cache
def font(sz,bold=False,serif=False):
    fn='/usr/share/fonts/opentype/noto/Noto'+('Serif' if serif else 'Sans')+'CJK-'+('Bold' if bold else 'Regular')+'.ttc'
    return ImageFont.truetype(fn,sz,index=2)
def glyph(d,xy,text,size,c,b=False,serif=False):
    d.text(xy,str(text),anchor='lt',font=font(size,b,serif),fill=c)
W,H=2560,1440
bg=(14,31,34);white=(245,246,233);muted=(186,208,201);amber=(254,185,85);mint=(116,251,200)
vign=Image.new('RGBA',(W,H));g=ImageDraw.Draw(vign)
for y in range(325):
    g.line((0,y,W,y),fill=(*bg,round(205*(1-y/325)**1.4)))
for y in range(1075,1440):
    g.line((0,y,W,y),fill=(*bg,round(244*min(1,(y-1075)/270)**.96)))
heads=['原路线被占住','第一条旁路也走不通','把两个堵点都留在地图上','窄门前，车停下了']
for n in range(a.first,a.last+1):
    k,t,part=frame_at(n);bundle=load(k);m=bundle[1];idx,r=sample(bundle,t);evs=events(m,t)
    raw=Image.open(a.raw/f'{n:04d}.jpg').convert('RGB');assert raw.size==(W,H)
    raw.paste(vign,(0,0),vign);d=ImageDraw.Draw(raw);accent=mint if part==2 else amber
    # 顶部以示意模型的镜头标题开场，不伪装成实机摄像头。
    glyph(d,(85,62),'巡检机器人    /    路线试验',38,white,True)
    d.line((87,130,645,130),fill=muted,width=2);glyph(d,(86,153),'岔口  ·  连续跟拍' if k=='two' else '窄门  ·  单独一次运行',29,muted)
    glyph(d,(2035,58),'仿真时刻',28,muted);glyph(d,(2224,46),f'{t:04.1f} 秒',43,white,True)
    glyph(d,(2035,118),'速度指令',28,muted);glyph(d,(2224,111),f"{r['v']:.2f} m/s",36,white,True)
    # 引线与文字只标场景中确有的实体，不把仿真真值当成规划器观测。
    for j,(u,v) in enumerate(proj[str(n)]):
        if not 230<u<2280 or not 280<v<1055:continue
        if part in (0,3) and j!=0:continue
        if part in (1,2) and j!=1:continue
        tx=u+100;ty=v-76;name='窄口占位' if k=='gate' else ('占位 A' if j==0 else '占位 B')
        d.line((u,v,u+31,v-51,tx-5,ty+24),fill=white,width=3)
        d.ellipse((u-4,v-4,u+4,v+4),fill=white)
        d.rounded_rectangle((tx-4,ty-3,tx+168,ty+47),6,fill=bg)
        glyph(d,(tx+8,ty+7),name,31,white,True)
    ev=m['replans']
    if part==0:
        body=('直线去一号点，A 挡在车头前。' if t<ev[0]['observation_start_s'] else '车先停住，等静止扫描积满两秒。')
    elif part==1:
        body=('琥珀线是绕开 A 的新路线。下一个堵点在弯外。' if t<ev[1]['observation_start_s'] else 'B 也不动。旧路线穿过它，车再次停住。')
    elif part==2:
        body=('绿线绕到 B 的外侧；白线只画车已经走过的位置。' if t<m['inspections'][0]['time_s']-1e-7 else '重新接回一号点，原定巡检顺序不变。')
    else:
        body=('换一张地图。两边都是墙，障碍物卡在唯一通道里。' if t<ev[0]['time_s'] else ('找不到旁路，前进指令保持为零。' if t<m['duration_s']-1e-7 else '等待满十二秒，任务结束；没有检查点被误记为完成。'))
    glyph(d,(86,1196),f'0{part+1}   /   04',30,accent,True)
    glyph(d,(81,1240),heads[part],78,white,True,True);glyph(d,(85,1353),body,35,white)
    glyph(d,(2115,1356),'三维重建  /  非实拍',28,muted)
    raw.save(a.out/f'{n:04d}.jpg',quality=95,subsampling=0)
