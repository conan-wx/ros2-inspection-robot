"""两次独立闭环运行按同一仿真时刻对齐。所有点位取 CSV 行，不重跑规划。"""
from pathlib import Path
import json,math,sys,argparse
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE.parent))
from 画面组件 import *
from 读轨迹 import *
W,H,FPS=2560,1440,20;paper='#f1f0e4';ink='#193137';dark='#133a40';muted='#516b69';moss='#166b5d';ochre='#cd6034';thin='#c5d1c2';amber='#eb9b46'
base=Image.new('RGB',(W,H),paper);smap=json.loads(MAP.read_text());d=ImageDraw.Draw(base)
d.rectangle((0,0,W,80),fill=dark);txt(base,72,25,'巡检实验室   /   逐拍回放',31,'#f2f0e3','粗');txt(base,2015,26,'双节点仿真   ·   非实机录像',28,'#d1e3d8')
txt(base,72,127,'行人走开后，哪一拍起步？',79,ink,'衬')
# 两个窗都用等比例米制轴，同一坐标系与相同裁切。
SX,SY=286,286
def screen(x,y,i):return (int(683+(i*1235)+(x-3.35)*SX),int(704-(y-2.15)*SY))
def cap(n):return max(0,min(255,int(n)))
def ptline(d,p,fill,w=2):d.line(p,fill=fill,width=w)
for i,name in enumerate(('一帧净空','三帧净空')):
    x0=70+i*1235
    d.rectangle((x0,324,x0+1186,955),fill='#e3e8da',outline=thin,width=2)
    for z in [k/4 for k in range(-1,26)]:
        sx,sy=screen(z,z,i)
        if x0<sx<x0+1186:ptline(d,((sx,325),(sx,954)),'#bfcdbd' if z==int(z) else '#d3ddce',3 if z==int(z) else 1)
        if 325<sy<954:ptline(d,((x0+1,sy),(x0+1185,sy)),'#bfcdbd' if z==int(z) else '#d3ddce',3 if z==int(z) else 1)
    d.line((x0+945,894,x0+1088,894),fill=ink,width=5)
    txt(base,x0+945,908,'0.5 m',21,muted,'数')
    txt(base,x0+32,357,name,42,ink,'粗');txt(base,x0+32,429,'前方  ↑',25,muted)
    d.rectangle((x0,961,x0+1186,1077),fill='#dbe4d7')
d.line((72,1140,2480,1140),fill=thin,width=2)
txt(base,74,1158,'线速度指令',35,ink,'粗');txt(base,74,1219,'m/s',29,muted,'数')
# 时间条的窗随工况自适应，非连续剪辑处切换到对应轨迹。
@lru_cache
def graph(case):
    img=Image.new('RGBA',(W,234));dd=ImageDraw.Draw(img);x1,x2=400,2460;y1,y2=39,171
    lo,hi=(1.6,8.3) if case in (NCASE,SAME) else (0,log(STAY,NEW)[1][-1])
    def gx(t):return int(x1+(x2-x1)*(t-lo)/(hi-lo))
    def gy(v):return int(y2-v*(y2-y1)/.67)
    for k in [0,0.3,0.6]:
        yy=gy(k);dd.line((x1,yy,x2,yy),fill=thin,width=2);txt(img,316,yy-11,f'{k:.1f}',24,muted,'数')
    for s in range(math.ceil(lo),math.floor(hi)+1):
        x=gx(s);dd.line((x,y1,x,y2),fill=thin,width=1);txt(img,x-9,y2+9,str(s),23,muted,'数')
    for i,rule in enumerate([OLD,NEW]):
        rows,tt=log(case,rule);coords=[];last=None
        for q in rows:
            if lo<=q['t']<=hi:
                x=gx(q['t']);y=gy(q['v'])
                if last is not None:coords.append((x,last))
                coords.append((x,y));last=y
        if len(coords)>1:dd.line(coords,fill=ochre if i==0 else moss,width=9 if i==0 else 4)
    return img,gx,gy,lo,hi
def frame(f):
    sec=(f-1)/FPS;case,t,_=frame_t(sec,False);im=base.copy();d=ImageDraw.Draw(im)
    txt(im,75,248,f'工况  /  {case}     ·     两种规则各跑一次，共用同一行人轨迹',34,muted)
    txt(im,2110,149,f"{math.floor(t*10+.0001)/10:05.1f} s",61,ink,'数')
    for i,rule in enumerate((OLD,NEW)):
        row,idx=sample(case,rule,t);x0=70+i*1235
        sx,sy=screen(row['x'],row['y'],i);px,py=screen(row['obstacle_x'],row['obstacle_y'],i);yaw=row['yaw']
        def trans(a,b):
            return screen(row['x']+math.cos(yaw)*a-math.sin(yaw)*b,row['y']+math.sin(yaw)*a+math.cos(yaw)*b,i)
        # 在局部图层裁切，以免离开观察窗的轨迹画到页眉或另一个图上。
        layer=Image.new('RGBA',(1185,629));dd=ImageDraw.Draw(layer)
        def pt(q):return q[0]-x0-1,q[1]-325
        track=log(case,rule)[0][max(0,idx-29):idx+1]
        rc=[pt(screen(z['x'],z['y'],i)) for z in track];pc=[pt(screen(z['obstacle_x'],z['obstacle_y'],i)) for z in track]
        if len(rc)>1:
            dd.line(rc,fill=moss,width=7);dd.line(pc,fill=ochre,width=4)
        if row['release_state'] in ('occupied','confirm','released','expired'):
            dd.line([pt(trans(a,b)) for a,b in [(0,-.275),(.71,-.275),(.71,.275),(0,.275)]],fill=moss,width=4)
        for (x,y),rad,col in [(pt((sx,sy)),smap['robot_radius'],moss),(pt((px,py)),smap['moving_radius'],ochre)]:
            r=rad*SX;dd.ellipse((x-r,y-r,x+r,y+r),outline=col,width=4)
            rr=14 if col==ochre else 12;dd.ellipse((x-rr,y-rr,x+rr,y+rr),fill=col)
        dd.polygon([pt(trans(a,b)) for a,b in [(.19,0),(-.075,.09),(-.04,0),(-.075,-.09)]],fill=moss)
        im.paste(layer,(x0+1,325),layer)
        d.rectangle((x0+16,339,x0+270,487),fill='#e3e8da')
        txt(im,x0+32,357,'一帧净空' if i==0 else '三帧净空',42,ink,'粗');txt(im,x0+32,429,'前方  ↑',25,muted)
        c=row['clear_count']; rel=row['release_state']
        labels={'track':'行驶','occupied':'有占位','confirm':f'净空 {c} 拍','released':f'净空 {c} 拍，起步','expired':'等候超时','none':'结束'}
        lab='超时停车' if row['state']=='blocked' else labels.get(rel,'行驶')
        txt(im,x0+32,993,lab,39,ink,'粗')
        txt(im,x0+573,1005,'指令',26,muted);txt(im,x0+660,989,f"{row['v']:.2f} m/s",42,moss if i else ochre,'数')
    txt(im,76,1096,'青色：小车及停车观察区     ·     橙色：行人占用圆（世界真值，仅用于绘图）',27,muted)
    g,gx,gy,lo,hi=graph(case);im.paste(g,(0,1150),g)
    xx=gx(max(lo,min(hi,t)));d.line((xx,1176,xx,1332),fill='#263e3f',width=4)
    d.line((80,1313,118,1313),fill=ochre,width=6);txt(im,128,1300,'一帧',24,ink);d.line((211,1313,249,1313),fill=moss,width=5);txt(im,259,1300,'三帧',24,ink)
    txt(im,80,1380,'每一拍 0.1 秒。上图按采样位置绘制；速度是发出的指令，单位米/秒。',25,muted)
    txt(im,2181,1380,'横轴：仿真秒',25,muted)
    return im
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('out',type=Path);p.add_argument('--frame',type=int);a=p.parse_args()
    if a.frame:frame(a.frame).save(a.out)
    else:encode(frame,480,FPS,a.out)
