"""原尺寸绘图。几何单位为米，时间数据的取样见《逐拍回放.py》。"""
from functools import lru_cache
from pathlib import Path
import math
from PIL import Image, ImageDraw, ImageFont

W,H=2560,1440
P='#f2efe7'; INK='#182f31'; LOW='#485e5c'; RULE='#c3c9bc'; CANVAS='#162f30'; BORDER='#365253'
GRID='#264240'; TEAL='#81e9c6'; MINT='#b9f5dd'; CORAL='#ffac80'; WHT='#fffef8'; MUTED='#a7c4ba'
DARK_TEAL='#116456'; BRICK='#8d4227'
FONTDIR=Path('/usr/share/fonts/opentype/noto')
FONTS={'文':FONTDIR/'NotoSansCJK-Regular.ttc','粗':FONTDIR/'NotoSansCJK-Bold.ttc','题':FONTDIR/'NotoSerifCJK-Bold.ttc','数':Path('/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf')}
@lru_cache(maxsize=256)
def font(key,sz):
    return ImageFont.truetype(str(FONTS[key]),sz,index=0 if key=='数' else 2)
@lru_cache(maxsize=1800)
def glyph(s,sz,col,key):
    f=font(key,sz); l,t,r,b=f.getbbox(s,anchor='lt')
    g=Image.new('RGBA',(max(1,r-l+2),max(1,b-t+2)))
    ImageDraw.Draw(g).text((-l,-t),s,font=f,fill=col,anchor='lt')
    return g
def word(im,x,y,s,sz=32,col=INK,key='文',align='l'):
    g=glyph(str(s),sz,col,key);xx=int(x)-(g.width if align=='r' else g.width//2 if align=='c' else 0)
    im.paste(g,(xx,int(y)),g)
def line(d,xy,col,w=2):
    d.line(xy,fill=col,width=w)
def circ(d,x,y,r,fill,ol=None,w=1):
    d.ellipse((int(x-r),int(y-r),int(x+r),int(y+r)), fill=fill,outline=ol,width=w)
def rr(d,box,rad,fill,ol=None,w=1):
    d.rounded_rectangle(tuple(map(int,box)),radius=rad,fill=fill,outline=ol,width=w)
def pill(im,x,y,s,fg,bg,sz=30):
    g=glyph(s,sz,fg,'粗'); d=ImageDraw.Draw(im);rr(d,(x,y,x+g.width+46,y+53),26,bg); word(im,x+23,y+10,s,sz,fg,'粗')
# A same-scale, locally cropped diagram; axes align with the simulator.
X0,Y0,XR,YB=74,285,1449,958
SCALE=255
def mp(x,y):
    return round(674+(x-3)*SCALE),round(787-(y-2.05)*SCALE)
@lru_cache(maxsize=1)
def background():
    im=Image.new('RGB',(W,H),P); d=ImageDraw.Draw(im)
    d.rectangle((0,0,W,74),fill=INK)
    word(im,75,20,'巡检手记',31,WHT,'粗'); word(im,270,23,'/    原生仿真逐拍回放',27,MUTED)
    word(im,2484,22,'ROS 2 Humble    /    双节点仿真',26,MUTED,align='r')
    d.rectangle((X0,Y0,XR,YB),fill=CANVAS)
    for k in range(-32,50):
        x,y=mp(k*.25,k*.25)
        co=BORDER if k%4==0 else GRID
        if X0<x<XR: line(d,(x,Y0,x,YB),co,2 if k%4==0 else 1)
        if Y0<y<YB: line(d,(X0,y,XR,y),co,2 if k%4==0 else 1)
    d.rectangle((X0,Y0,XR,Y0+70),fill=CANVAS)
    word(im,X0+31,Y0+20,'停车位置附近 · 俯视',28,WHT,'粗')
    word(im,XR-30,Y0+23,'实线：小车轨迹',24,MUTED,align='r')
    line(d,(1122,887,1122+round(SCALE*.5),887),MUTED,5)
    for x in (1122,1122+round(SCALE*.5)):line(d,(x,880,x,893),MUTED,3)
    word(im,1121,903,'0.5 m',24,MUTED,'数')
    # Clock panel.
    word(im,1518,298,'这一步的两个时钟',32,LOW,'粗')
    line(d,(1518,356,2484,356),RULE,2)
    for y in (608,827):line(d,(1518,y,2484,y),RULE,2)
    word(im,1518,399,'仿真时标',37,INK,'粗'); word(im,1518,471,'世界步号',27,LOW)
    word(im,1518,657,'墙钟经过',37,INK,'粗'); word(im,1518,727,'第 49 拍首个发送机会起算',27,LOW)
    line(d,(75,1010,2484,1010),INK,3)
    return im
def top(im,n,title,desc,case):
    word(im,74,111,f'{n:02d}',83,DARK_TEAL,'数'); word(im,243,106,title,76,INK,'题')
    word(im,247,220,desc,31,LOW)
    p=glyph(case,31,DARK_TEAL,'粗');pill(im,2478-p.width-46,138,case,DARK_TEAL,'#d8e6db',31)
def mapdraw(im,tr,r,phase):
    d=ImageDraw.Draw(im)
    # use local cropping so no geometry can be drawn outside this pane.
    t=im.crop((X0,Y0+71,XR,YB)); dd=ImageDraw.Draw(t)
    def pos(x,y):
        xx,yy=mp(float(x),float(y));return xx-X0,yy-Y0-71
    x,y,yaw=float(r['x']),float(r['y']),float(r['yaw'])
    path=[pos(p['x'],p['y']) for p in tr if float(p['t'])<=float(r['t'])]
    if len(path)>1:dd.line(path,fill='#4d9c87',width=7)
    px,py=pos(r['obstacle_x'],r['obstacle_y']);pr=round(.30*SCALE)
    circ(dd,px,py,pr,None,'#aa8265',3);circ(dd,px,py,14,CORAL)
    def trns(a,b):
        return pos(x+math.cos(yaw)*a-math.sin(yaw)*b,y+math.sin(yaw)*a+math.cos(yaw)*b)
    if phase==1 and float(r['t'])<4.9 or phase in (2,3) and float(r['t'])<=4.9:
        dd.line([trns(.0,-.275),trns(.71,-.275),trns(.71,.275),trns(.0,.275)],fill='#67a997',width=3)
    bx,by=pos(x,y);rrad=round(.24*SCALE)
    circ(dd,bx,by,rrad,'#214b46',TEAL,4)
    dd.polygon([trns(a,b) for a,b in [(.18,0),(-.10,.095),(-.055,0),(-.10,-.095)]],fill=MINT)
    xx,yy=mp(x,y);wx,wy=mp(float(r['obstacle_x']),float(r['obstacle_y']))
    im.paste(t,(X0,Y0+71))
    word(im,xx-96,yy+73,'小车',26,MINT,'粗')
    if wx<1240:word(im,wx+pr+12,wy-17,'行人',25,CORAL,'粗')
    # Map position at this sample. Phase labels explicitly refer to the observed run.
    word(im,110,892,f'车心 ({x:.3f}, {y:.3f}) m',28,WHT,'粗')
def clocks(im,stamp,elapsed,held,desc):
    # elapsed in milliseconds, local monotonic clock, never reconstructed from simulation dt.
    for val,u,y,clr in [(f'{stamp:.1f}','s',399,DARK_TEAL),(f'{elapsed:.1f}' if elapsed is not None else '—','ms',657,BRICK)]:
        word(im,2367,y,val,108,clr,'数',align='r');word(im,2400,y+58,u,34,clr,'数')
    word(im,1519,508,held,29,LOW)
    word(im,1519,870,desc,33,INK,'粗')
def labels(im,stage,main,detail):
    word(im,75,1049,stage,29,DARK_TEAL,'粗')
    word(im,76,1134,main,48,INK,'粗')
    word(im,76,1214,detail,29,LOW)
def attempts(im,events,idx,title,mode):
    """Recent transmission opportunities; not a continuous-time chart."""
    d=ImageDraw.Draw(im); right=2483; x0=1519; n=10; w=80;gap=14
    word(im,x0,1048,title,29,LOW,'粗')
    beg=max(0,idx-9);cur=events[beg:idx+1] if idx>=0 else []
    for j in range(n):
        x=x0+j*(w+gap);y=1101
        e=cur[j] if j<len(cur) else None
        fill=('#f2d4c0' if e and not e['sent'] else '#bce5d4' if e else '#e5e5dc')
        rr(d,(x,y,x+w,y+90),9,fill)
        if e:
            sy=y+37
            if e['sent']:line(d,(x+21,sy+7,x+35,sy+20,x+60,sy-6),DARK_TEAL,6)
            else:line(d,(x+25,sy+6,x+55,sy+6),BRICK,5)
            word(im,x+w/2,y+99,str(e['attempt']),21,LOW,'数',align='c')
    word(im,x0,1252,mode,26,LOW)
def footer(im,f,n):
    d=ImageDraw.Draw(im)
    line(d,(75,1334,2483,1334),RULE,2)
    word(im,76,1365,'车与行人均取自仿真记录，非实机。',25,LOW)
    word(im,1238,1365,'关键事件慢放；画面时长不等于试验墙钟时长。',25,LOW,align='c')
    word(im,2483,1366,f'{f//20:02d}  /  {n//20:02d} s',25,LOW,'数',align='r')
    d.rectangle((0,1433,round(W*(f+1)/n),1439),fill=DARK_TEAL)
def fullmap(im,scene,trace,row,arrivals):
    """全场快放，路线只画到当前采样；圈号来自地图，不等于已经到点。"""
    d=ImageDraw.Draw(im);d.rectangle((X0,Y0,XR,YB),fill=CANVAS)
    xmin,ymin,xmax,ymax=scene['bounds'];s=min(765/(xmax-xmin),516/(ymax-ymin))
    base_x,base_y=280,916
    def proj(x,y):return round(base_x+(float(x)-xmin)*s),round(base_y-(float(y)-ymin)*s)
    gx,gy=proj(xmin,ymax);hx,hy=proj(xmax,ymin)
    d.rectangle((gx,gy,hx,hy),fill='#203b3a',outline='#6a867b',width=4)
    for i in range(int(xmin)+1,int(xmax)):
        x,y=proj(i,ymin);line(d,(x,gy,x,hy),BORDER,1)
    for i in range(int(ymin)+1,int(ymax)):
        x,y=proj(xmin,i);line(d,(gx,y,hx,y),BORDER,1)
    for x1,y1,x2,y2 in scene['shelves']:
        a,b=proj(x1,y2),proj(x2,y1);rr(d,(*a,*b),3,'#425b53')
    path=[proj(p['x'],p['y']) for p in trace if float(p['t'])<=float(row['t'])]
    if len(path)>1:d.line(path,fill=TEAL,width=7)
    tt=float(row['t']);seen={a['id'] for a in arrivals if float(a['time_s'])<=tt+1e-8}
    for i,(x,y) in enumerate(scene['waypoints'],1):
        px,py=proj(x,y);circ(d,px,py,21,MINT if i in seen else CANVAS,MUTED,3)
        word(im,px,py-11,str(i),21,INK if i in seen else MUTED,'数',align='c')
    px,py=proj(row['obstacle_x'],row['obstacle_y']);circ(d,px,py,10,CORAL)
    bx,by=proj(row['x'],row['y']);circ(d,bx,by,12,MINT,INK,3)
    word(im,108,311,'复核全程 · 轨迹快放',30,WHT,'粗');word(im,1430,314,'地图单位：米',24,MUTED,align='r')
    word(im,945,485,'巡检点',31,MUTED);word(im,943,559,f'{len(seen)} / 4',69,MINT,'数')
    word(im,946,685,'青线：已经走过的路径',27,MUTED);word(im,946,741,'橙点：行人位置',27,MUTED)
