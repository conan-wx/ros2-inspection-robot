"""片名、事件刻度和计数均在2K原画布内合成；中途切换工况时从头读取对应记录。"""
from pathlib import Path
import sys,argparse
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE.parent))
from 读轨迹 import *
from 画面组件 import *
from PIL import ImageOps
W,H=2560,1440;FPS=16
cream='#f6efe0';mute='#c0c5bf';hot='#ffc46d';green='#8de2c3'
mask=Image.new('L',(W,1));mask.putdata([int(190*max(0,1-x/1400)**1.22) for x in range(W)]);mask=mask.resize((W,H))
left=Image.new('RGB',(W,H),(16,28,31))
def frame(raw,f):
    sec=(f-1)/FPS;case,t,cut=frame_t(sec,True);q,_=sample(case,NEW,t)
    im=Image.open(raw/f'{f:04d}.jpg').convert('RGB');im.paste(left,(0,0),mask);d=ImageDraw.Draw(im)
    d.rectangle((0,0,W,76),fill='#15252a');d.rectangle((0,1206,W,H),fill='#15252a')
    txt(im,82,24,'巡检实验室    /    行人让行',28,cream,'粗')
    txt(im,2112,25,'三维示意  ·  仿真数据',27,mute)
    labels=[('01  /  车前有人','现在，','该起步吗？','行人刚离开车头的观察区。'),('02  /  短暂折返','刚空两拍，','人又回来了。','绿线标出停车时的观察区。'),('03  /  再次离开','连看三拍，','小车才走。','三次测距各隔 0.1 秒。'),('04  /  持续占道','如果那个人','一直不走呢？','另一场试验，同一条路。')]
    n,a,b,desc=labels[cut]
    if cut==1 and q['t']<events()['back']:
        if q['t']<events()['clear']:a,b='还在等','第一拍净空。'
        elif q['clear_count']==1:a,b='刚空一拍，','车仍然停着。'
        else:a,b='只空两拍，','车仍然停着。'
    if cut==2 and q['t']<events()['reopen']:
        a,b='前方仍占道，','计数为零。'
    elif cut==2 and q['t']<events()['go']:
        a,b='行人走开，','重新数三拍。'
    if cut==0 and t<events()['clear']:desc='小车正在接近横穿路线。' if t<events()['stop'] else '有人挡在前面，小车先停住。'
    txt(im,85,158,n,32,hot,'粗');txt(im,80,245,a,94,cream,'衬');txt(im,80,362,b,94,cream,'衬')
    d.line((85,506,170,506),fill=hot,width=5);txt(im,85,549,desc,35,cream)
    txt(im,85,1028,'模拟时刻',28,mute);txt(im,82,1082,f"{q['t']:05.1f} s",60,cream,'数')
    # 选择的确是连续净空数，release 后下一帧正常跟踪会归零，不能显示为又见到障碍。
    rel=q['release_state'];c=q['clear_count'];ok=rel=='released'
    status={'occupied':'车前占道','confirm':'继续等候','released':'允许起步','expired':'等候超时','track':'沿路线行驶','none':'结束','timeout':'等候超时'}.get(rel,'等候')
    if q['state']=='blocked':status='超时，保持停车'
    txt(im,86,1245,'连续净空',31,mute);txt(im,86,1318,'每格一次激光观察',27,mute)
    for i in range(3):
        x=470+178*i;lit=rel in ('confirm','released') and c>i
        d.rounded_rectangle((x,1259,x+143,1353),radius=12,fill='#a5e8cd' if lit else '#2c4045')
        txt(im,x+41,1283,f'0{i+1}',39,'#15332f' if lit else '#839593','数')
    txt(im,1100,1245,'控制器',31,mute);txt(im,1100,1301,status,47,green if ok else cream,'粗')
    txt(im,1750,1245,'线速度指令',31,mute);txt(im,1750,1301,f"{q['v']:+.2f} m/s",47,cream,'数')
    d.line((80,1410,2480,1410),fill='#324a4f',width=3);d.line((80,1410,80+2400*f/288,1410),fill=green,width=3)
    return im
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('raw',type=Path);p.add_argument('out',type=Path);p.add_argument('--frame',type=int);a=p.parse_args()
    if a.frame:frame(a.raw,a.frame).save(a.out)
    else:encode(lambda f:frame(a.raw,f),288,FPS,a.out)
