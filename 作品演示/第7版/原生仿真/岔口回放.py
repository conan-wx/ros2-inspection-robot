#!/usr/bin/env python3
"""两次运行对齐到同一仿真时刻。交互窗口、逐帧导出与录像共用同一绘图入口。"""
from pathlib import Path
import argparse,subprocess,sys,os,math
from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W
HERE=Path(__file__).resolve().parent
sys.path.append(str(HERE.parents[1]/'制作工具'))
from 巡检回放 import label,dot,line,polyline,rect,color
from 轨迹读数 import load,sample,done,events,through,obstacles
Wx,Hx,FPS=2560,1440,24
INK='#192e32';DIM='#506466';BG='#f1f1e8';PAPER='#fbfbf4';EDGE='#bac7bc';MINT='#087c69';ORANGE='#ac471c';ROSE='#cb462c';PURPLE='#695688';YELLOW='#f2c885';COOL='#b2e1ce'
STATE={'tracking':'驶向检查点','yield':'停车观察','inspect':'检查点驻留','blocked':'超时停车','complete':'巡检完成'}
def state(r):return STATE.get(r['state'].lower(),{'wait':'等待','track':'跟踪','inspecting':'检查点驻留'}.get(r['state'].lower(),r['state']))
class Replay:
    def __init__(self):
        self.B={k:load(k) for k in ['one','two','gate']}; self.total_frames=27*FPS
        self.second=self.B['two'][1]['replans'][1];self.first=self.B['two'][1]['replans'][0]
    def clock(self,s):
        if s<21:
            m=self.B['two'][1];return False,through(s,[(0,0),(3.3,self.first['time_s']),(7.2,self.second['observation_start_s']),(9.5,self.second['time_s']),(15,m['inspections'][0]['time_s']),(20,m['duration_s'])])
        m=self.B['gate'][1];return True,through(s,[(21,0),(23.5,m['replans'][0]['time_s']),(26,m['duration_s'])])
    def map(self,p,x,y,w,h,key,t,head,accent):
        sc,m,rs,_=self.B[key];i,r=sample(self.B[key],t);evs=events(m,t);n=done(m,t)
        rect(p,x,y,w,h,PAPER,EDGE,2,8);rect(p,x,y,10,h,accent);label(p,x+46,y+77,head,45,INK,72)
        label(p,x+w-236,y+77,f'{t:05.1f} s',40,accent,70,True)
        x0,y0,x1,y1=sc['bounds']; zoom=min((w-160)/(x1-x0),(h-276)/(y1-y0));left=x+(w-(x1-x0)*zoom)/2;top=y+107
        def xy(a,b):return left+(a-x0)*zoom,top+(y1-b)*zoom
        mw=(x1-x0)*zoom;mh=(y1-y0)*zoom;rect(p,left,top,mw,mh,'#e8ece2','#b9c7b8',1)
        for a in range(math.ceil(x0),math.floor(x1)+1):line(p,xy(a,y0),xy(a,y1),'#cbd5ca',1)
        for b in range(math.ceil(y0),math.floor(y1)+1):line(p,xy(x0,b),xy(x1,b),'#cbd5ca',1)
        for a,b,c,d in sc['shelves']:
            xx,yy=xy(a,d);rect(p,xx,yy,(c-a)*zoom,(d-b)*zoom,'#8a9b93','#788981',1,2)
        for z,(a,b) in enumerate(sc['waypoints'],1):
            xx,yy=xy(a,b);dot(p,xx,yy,14,accent if z<=n else PAPER,accent,2.8);label(p,xx-6,yy+7,z,19,'#ffffff' if z<=n else accent,65,True)
        for j,e in enumerate(evs):
            a,b,c,d=e['observed_box_m'];xx,yy=xy(a,d);p.setBrush(C.Qt.NoBrush);p.setPen(G.QPen(color(ORANGE if j==0 else PURPLE),2.5,C.Qt.DashLine));p.drawRect(C.QRectF(xx,yy,(c-a)*zoom,(d-b)*zoom))
        if evs and evs[-1].get('path_m') and n<evs[-1].get('leg',1):
            pts=[xy(a,b) for a,b in evs[-1]['path_m']]
            for u,v in zip(pts,pts[1:]):line(p,u,v,PURPLE,4,C.Qt.DashLine)
        for j,(a,b) in enumerate(obstacles(r),1):
            xx,yy=xy(a,b);dot(p,xx,yy,sc['moving_radius']*zoom,ROSE,'#8a392d',2)
            label(p,xx-7,yy+8,chr(64+j),23,'#ffffff',72,True)
        pts=[xy(g['x'],g['y']) for g in rs[:i+1]]+[xy(r['x'],r['y'])];polyline(p,pts,accent,6)
        xx,yy=pts[-1];rad=sc['robot_radius']*zoom;dot(p,xx,yy,rad,accent,'#ffffff',3)
        z=C.QPointF; cs=math.cos(r['yaw']);sn=-math.sin(r['yaw'])
        line(p,(xx,yy),(xx+rad*cs,yy+rad*sn),'#ffffff',4)
        ty=y+h-91;line(p,(x+44,ty-44),(x+w-42,ty-44),EDGE,1)
        label(p,x+46,ty+3,state(r),39,accent,70);label(p,x+w-363,ty+3,f"已改道 {sum(z['result']=='found' for z in evs)} 次",32,DIM)
        label(p,x+46,y+h-28,f"检查点  {n} / {len(sc['waypoints'])}",30,INK,60);label(p,x+w-365,y+h-28,f"速度指令  {r['v']:.2f} m/s",29,DIM)
    def draw(self,p,n):
        p.setRenderHint(G.QPainter.Antialiasing);p.setRenderHint(G.QPainter.TextAntialiasing);p.fillRect(C.QRectF(0,0,Wx,Hx),color(BG))
        s=n/FPS;gate,t=self.clock(s)
        label(p,76,87,'巡检实验室    /    双占位',34,MINT,68)
        label(p,73,181,'当第一条旁路也走不通' if not gate else '另一场试验：窄门没有旁路',77,INK,77)
        label(p,1710,92,'逐时刻回放    ／    平面等比',33,DIM,55)
        label(p,1710,166,'两组同钟；结束后本栏停表' if not gate else '独立地图；时间从零开始',36,INK,65)
        line(p,(75,214),(2485,214),EDGE,3)
        if not gate:
            for x,key,head,accent in [(76,'one','①  只准改道一次',ORANGE),(1290,'two','②  可再改一次',MINT)]:
                self.map(p,x,242,1194,938,key,min(t,self.B[key][1]['duration_s']),head,accent)
            if t<self.first['time_s']: note='A 占住原通路。两组车从同一位置出发。'
            elif t<self.second['observation_start_s']:note='两条轨迹仍重合：检测到 A 后，都选了第一条旁路。'
            elif t<self.second['time_s']:note='车在 B 前停车。第二组正在积累新的静止扫描。'
            elif t<self.B['one'][1]['duration_s']:note='一组停在 B 前；另一组保留 A 的观测框，再绕开 B。'
            else:note='一次组超时停在第一个点前；两次组继续原来的巡检顺序。'
        else:
            self.map(p,76,242,1194,938,'gate',t,'③  窄门封闭',ORANGE);sc,m,rs,_=self.B['gate'];e=m['replans'][0]
            label(p,1384,367,'没有路，就不发前进指令',53,INK,73)
            label(p,1385,463,'同样开放二次改道，窄门处只出现一个堵点。',36,DIM)
            for yy,idx,txt,val in [(585,0,'靠近窄口',0),(745,1,'观测后搜索，找不到通路',e['time_s']),(905,2,'等满时限，任务退出',m['duration_s'])]:
                active=t+1e-6>=val;dot(p,1400,yy-12,10,ORANGE if active else EDGE)
                label(p,1440,yy,txt,36,INK if active else DIM,64 if active else 46);label(p,2140,yy,f'{val:04.1f} s',37,ORANGE if active else DIM,58,True)
            note='窄门是单独的无路反例；没有第二次改道，也没有穿过障碍物。'
        label(p,78,1263,note,48,INK,68);line(p,(75,1311),(2485,1311),EDGE,2)
        for xx,col,tx in [(76,ROSE,'占道物 A / B'),(615,PURPLE,'虚线：当前规划'),(1232,MINT,'实线：已经走过的路')]:
            dot(p,xx+8,1374,8,col);label(p,xx+35,1386,tx,29,DIM,57)
        label(p,2020,1386,'原生仿真  ·  双节点记录',29,DIM)
class Window(W.QWidget):
    def __init__(self, replay):
        super().__init__()
        self.replay, self.n, self.frozen = replay, 0, False
        self.setWindowTitle("岔口改道对照")
        self.resize(1280, 720)
        self.timer = C.QTimer(self)
        self.timer.timeout.connect(self.advance)

    def advance(self):
        if not self.frozen and self.n + 1 < self.replay.total_frames:
            self.n += 1
            self.update()

    def keyPressEvent(self, e):
        if e.key() == C.Qt.Key_Space:
            self.frozen = not self.frozen
        elif e.key() in (C.Qt.Key_Left, C.Qt.Key_Right, C.Qt.Key_Home):
            self.n = (
                0 if e.key() == C.Qt.Key_Home else
                max(0, min(self.replay.total_frames - 1, self.n + (FPS if e.key() == C.Qt.Key_Right else -FPS)))
            )
            self.update()

    def paintEvent(self, event):
        p = G.QPainter(self)
        p.fillRect(self.rect(), color(BG))
        rt = min(self.width() / Wx, self.height() / Hx)
        p.translate((self.width() - Wx * rt) / 2, (self.height() - Hx * rt) / 2)
        p.scale(rt, rt)
        self.replay.draw(p, self.n)
        p.end()


def image_at(replay, n, img=None):
    if img is None:
        img = G.QImage(Wx, Hx, G.QImage.Format_RGB32)
    painter = G.QPainter(img)
    replay.draw(painter, n)
    painter.end()
    return img


def verify_window(app, window):
    window.resize(Wx, Hx)
    window.show()
    app.processEvents()
    def raw(img):
        view = img.constBits()
        view.setsize(img.sizeInBytes())
        return view.asstring(img.sizeInBytes())
    at = {0, FPS, 2 * FPS, 10 * FPS, window.replay.total_frames - 1}
    at |= {8 * FPS, 11 * FPS, 21 * FPS, 26 * FPS}
    for n in sorted(at):
        window.n = n
        window.repaint()
        assert raw(window.grab().toImage().convertToFormat(G.QImage.Format_RGB32)) == raw(image_at(window.replay, n)), n
    print(f"窗口与编码前图像：{len(at)} 帧在 2560×1440 逐字节一致")



def main():
    arg=argparse.ArgumentParser(description=__doc__)
    arg.add_argument("--video",type=Path);arg.add_argument("--frame",type=int,default=0)
    arg.add_argument("--png",type=Path);arg.add_argument("--check-window",action="store_true")
    a=arg.parse_args()
    if a.video or a.png or a.check_window:os.environ.setdefault("QT_QPA_PLATFORM","offscreen")
    app=W.QApplication([]);replay=Replay();window=Window(replay)
    if a.check_window:verify_window(app,window)
    if a.png: image_at(replay,a.frame).save(str(a.png))
    if a.video:
        c=["ffmpeg","-y","-hide_banner","-loglevel","error","-f","rawvideo","-pix_fmt","bgra","-s","2560x1440","-r",str(FPS),"-i","pipe:0","-an","-c:v","libx264","-threads","2","-preset","veryfast","-crf","19","-pix_fmt","yuv420p","-movflags","+faststart",str(a.video)]
        img=G.QImage(Wx,Hx,G.QImage.Format_RGB32)
        with subprocess.Popen(c,stdin=subprocess.PIPE) as proc:
            for n in range(replay.total_frames):
                ptr=image_at(replay,n,img).constBits();ptr.setsize(img.sizeInBytes());proc.stdin.write(ptr)
            proc.stdin.close()
            if proc.wait():raise RuntimeError("编码失败")
    elif not (a.png or a.check_window):
        window.show();window.timer.start(round(1000/FPS));return app.exec_()
if __name__=="__main__":sys.exit(main())
