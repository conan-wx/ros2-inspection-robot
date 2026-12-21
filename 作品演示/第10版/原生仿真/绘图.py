"""一帧为 2560×1440。地图以米为单位；箭头角度来自当拍的里程计。"""
import math
from pathlib import Path
from functools import lru_cache
from PIL import Image, ImageDraw, ImageFont

W,H=2560,1440
P='#f4f0e5'; INK='#1b3538'; LOW='#49605e'; RULE='#b9c5b9'; PAPER='#fcfaf4'
FIELD='#14383b'; GRID='#21474a'; SHELF='#42605d'; LINE='#79938b'
WHITE='#f8fbeb'; MINT='#96ead9'; GOLD='#fac67a'; DARK='#096152'; HOT='#994621'
FONT=Path('/usr/share/fonts/opentype/noto')
FONTS={'文':FONT/'NotoSansCJK-Regular.ttc','粗':FONT/'NotoSansCJK-Bold.ttc','题':FONT/'NotoSerifCJK-Bold.ttc','数':Path('/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf')}
@lru_cache(maxsize=240)
def ft(s,k):return ImageFont.truetype(str(FONTS[k]),s,index=0 if k=='数' else 2)
@lru_cache(maxsize=800)
def text_patch(t,s,k,c):
    f=ft(s,k); a,b,z,q=f.getbbox(t,anchor='lt'); im=Image.new('RGBA',(max(1,z-a+3),max(1,q-b+3)))
    ImageDraw.Draw(im).text((-a,-b),t,font=f,fill=c,anchor='lt');return im
def txt(im,x,y,t,s=34,c=INK,k='文',align='l'):
    g=text_patch(str(t),s,k,c);x=int(x)-(g.width if align=='r' else g.width//2 if align=='c' else 0)
    im.paste(g,(x,int(y)),g)
def pos(cx,cy,r,a):
    a=math.radians(a);return round(cx+r*math.cos(a)),round(cy-r*math.sin(a))
def rr(d,b,r,c,edge=None,w=1):d.rounded_rectangle(tuple(map(round,b)),r,fill=c,outline=edge,width=w)
def arc(d,cx,cy,r,lo,hi,color,w):d.line([pos(cx,cy,r,lo+(hi-lo)*i/80) for i in range(81)],fill=color,width=w)
def back(f,n,title,stanza,subtitle):
    im=Image.new('RGB',(W,H),P);d=ImageDraw.Draw(im)
    d.rectangle((0,0,W,92),fill=INK)
    txt(im,78,24,'仓库巡检     /     定向停留试验',32,WHITE,'粗')
    txt(im,2480,29,'ROS 2 Humble  ·  双节点仿真回放',28,'#d1e5d7',align='r')
    txt(im,76,128,f'{stanza:02d}',71,DARK,'数');txt(im,235,120,title,79,INK,'题')
    txt(im,238,237,subtitle,34,LOW)
    d.line((78,1314,2480,1314),fill=RULE,width=3)
    txt(im,78,1353,'仿真记录逐拍绘制   /   非实车录像',28,LOW)
    txt(im,2480,1353,f'{f/20:04.1f}  /  {n/20:.0f} s',30,LOW,'数',align='r')
    d.rectangle((0,1426,W,H),fill='#d0d6c7');d.rectangle((0,1426,round((f+1)/n*W),H),fill=DARK)
    return im
@lru_cache(maxsize=4)
def mapbase(bounds,shelves,points):
    im=Image.new('RGB',(1430,675),FIELD);d=ImageDraw.Draw(im)
    # x and y use the same scale; +y is up. Leave space outside the map for the scale bar.
    sx,sy=193,608
    scale=min(1072/(bounds[2]-bounds[0]),532/(bounds[3]-bounds[1]))
    def xy(x,y):return (round(sx+scale*(x-bounds[0])),round(sy-scale*(y-bounds[1])))
    a,b,c,e=bounds
    for i in range(math.ceil(a),math.floor(c)+1):d.line([xy(i,b),xy(i,e)],fill=GRID,width=2)
    for i in range(math.ceil(b),math.floor(e)+1):d.line([xy(a,i),xy(c,i)],fill=GRID,width=2)
    d.rectangle((*xy(a,e),*xy(c,b)),outline=LINE,width=3)
    for i,(a,b,c,e) in enumerate(shelves):
        xx,yy=xy(a,e); zz,qq=xy(c,b);d.rectangle((xx,yy,zz,qq),fill=SHELF,outline='#7a938b',width=3)
        for y in range(yy+17,qq-7,18):d.line((xx+8,y,zz-8,y),fill='#53726c',width=2)
    txt(im,39,26,'仓库平面',29,WHITE,'粗')
    startx,starty=xy(bounds[0],bounds[1]);d.line((startx,631,startx+round(scale),631),fill=MINT,width=3)
    txt(im,startx+round(scale)+10,619,'1 m',22,'#afcabe','数')
    txt(im,1392,27,'轨迹：当次试验已经走过的路',25,'#c6dbce',align='r')
    return im,scale,(sx,sy)
def mapdraw(im,r,idx,floor):
    bounds=tuple(floor['bounds']);pkg=mapbase(bounds,tuple(map(tuple,floor['shelves'])),tuple(map(tuple,floor['waypoints'])))
    pic=pkg[0].copy();d=ImageDraw.Draw(pic);sc=pkg[1];sx,sy=pkg[2]
    def xy(x,y):return (round(sx+sc*(x-bounds[0])),round(sy-sc*(y-bounds[1])))
    row=r.rows[idx];now=row['t']; pts=[xy(v['x'],v['y']) for v in r.rows[:idx+1]]
    if len(pts)>1:d.line(pts,fill=MINT,width=7,joint='curve')
    times={int(v['waypoint']):v['t'] for v in r.sign}
    for i,p in enumerate(floor['waypoints'],1):
        x,y=xy(*p);ok=i in times and times[i]<=now;active=int(row['waypoint'])==i
        col=MINT if ok else GOLD if active else LINE
        rr(d,(x-12,y-12,x+12,y+12),5,col if ok else FIELD,col,3)
        txt(pic,x+16,y-30,f'{i:02d}',28,col,'数')
    x,y=pts[-1];yaw=math.degrees(row['yaw']);d.ellipse((x-19,y-19,x+19,y+19),fill=FIELD,outline=WHITE,width=3)
    d.polygon([pos(x,y,34,yaw),pos(x,y,18,yaw+132),pos(x,y,11,yaw+180),pos(x,y,18,yaw-132)],fill=WHITE)
    txt(pic,1386,182,'已签收',31,'#bdd2c6',align='r');txt(pic,1386,244,f'{sum(v["t"]<=now for v in r.sign)} / 4',67,MINT,'数',align='r')
    txt(pic,1386,439,'仿真时刻',29,'#bdd2c6',align='r');txt(pic,1386,490,f'{now:.1f} s',49,WHITE,'数',align='r')
    txt(pic,1386,613,'圆箭头：车头',26,WHITE,align='r')
    im.paste(pic,(76,318))
def compass(im,row,legacy):
    d=ImageDraw.Draw(im); x,y=1536,318;rr(d,(x,y,2483,993),0,PAPER)
    txt(im,x+38,y+28,f'第 {int(row["waypoint"]):02d} 个检查点',32,LOW,'粗')
    txt(im,2447,y+29,'放大看车头',29,LOW,align='r')
    cx,cy,rad=1788,648,154
    actual=math.degrees(row['yaw']);tar=row['target_deg']
    d.ellipse((cx-rad,cy-rad,cx+rad,cy+rad),outline='#a5b6aa',width=3)
    for a in range(0,360,10):d.line([pos(cx,cy,rad-12 if a%90 else rad-21,a),pos(cx,cy,rad+3,a)],fill='#97a79a',width=3)
    txt(im,cx+rad+16,cy-14,'0°',23,LOW,'数');txt(im,cx,cy-rad-40,'90°',23,LOW,'数','c')
    # Sector of ±5° and a longer hairline at target orientation (for the legacy replay it is a reference only).
    shade='#e2b575' if legacy else '#b9d9c5';edge=HOT if legacy else DARK
    w=15;arc(d,cx,cy,rad+8,tar-5,tar+5,edge,w)
    d.polygon([(cx,cy)]+[pos(cx,cy,rad-16,tar-5+i*.5) for i in range(21)],fill=shade)
    d.line([(cx,cy),pos(cx,cy,rad+24,tar)],fill=edge,width=4)
    d.polygon([pos(cx,cy,rad-22,actual),pos(cx,cy,40,actual+135),pos(cx,cy,28,actual+180),pos(cx,cy,40,actual-135)],fill=INK)
    d.ellipse((cx-8,cy-8,cx+8,cy+8),fill=WHITE)
    txt(im,2035,497,'车头朝向',27,LOW);txt(im,2035,537,f'{actual:+.1f}°',56,INK,'数')
    txt(im,2035,643,'参考方向' if legacy else '签收方向',27,LOW);txt(im,2035,685,f'{tar:.0f}°',56,edge,'数')
    d.line((1572,855,2445,855),fill=RULE,width=2)
    txt(im,1571,890,'位置误差',27,LOW);txt(im,1571,929,f'{row["position_error_m"]:.3f} m',34,INK,'数')
    txt(im,2029,890,'航向误差（目标 − 实际）',27,LOW);txt(im,2029,929,f'{row["error_deg"]:+.1f}°',34,INK,'数')
