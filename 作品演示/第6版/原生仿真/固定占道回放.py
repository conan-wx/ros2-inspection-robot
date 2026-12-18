#!/usr/bin/env python3
"""同一 Qt 绘图入口供交互窗口和原生录像使用。"""
import argparse, math, os, subprocess,sys
from pathlib import Path
from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W
HERE=Path(__file__).resolve()
sys.path[:0]=[str(HERE.parents[1]),str(HERE.parents[3]/"作品演示"/"制作工具")]
from 回放数据 import CASES,load,sample,completed
from 巡检回放 import label,dot,line,polyline,rect,color
Wx,Hx,FPS,SECONDS=2560,1440,24,26
BG="#102129";PANEL="#183038";EDGE="#354d55";LIGHT="#e9eeea";INK="#ecf3ed";SUB="#abbfbd"
CYAN="#69e7cb";BLUE="#acf2e3";ORANGE="#ffab67";A="#a44e24";B="#007c6c";M="#566e78";MAP="#e8eee7";DIM="#89a39e"
STATE={"tracking":"跟踪路线","complete":"巡检完成","inspect":"检查点驻留","yield":"停车等待","blocked":"等待超时 · 退出","replan":"寻找旁路","replanning":"寻找旁路"}
def ratio(z):return max(0,min(1,z))
def clipped_time(z,d):return min(d,max(0,z))
class Replay:
    def __init__(self):
        self.b=[load(n) for n in CASES]
        self.total_frames=SECONDS*FPS
    def draw(self,p,n):
        p.setRenderHint(G.QPainter.Antialiasing);p.setRenderHint(G.QPainter.TextAntialiasing);p.fillRect(C.QRectF(0,0,Wx,Hx),color(BG))
        at=n/FPS; alt=at>=17
        if not alt:
            cap=self.b[1][1]["duration_s"]
            # 前 12 仿真秒放慢显示，便于分辨首次规划与绕开动作。
            t=at*2 if at<6 else 12+(cap-12)*ratio((at-6)/10)
            tracks=(0,1);times=[clipped_time(t,self.b[j][1]["duration_s"]) for j in tracks]
            title="同一处占道，两种巡检结果";desc="转运区 / 同一地图、同一固定障碍物"
            rate=("2×" if at<6 else f"{(cap-12)/10:.1f}×") if at<16 else "终态停帧"
        else:
            cap=self.b[2][1]["duration_s"];u=ratio((at-17)/8)
            tracks=(2,);times=[cap*u];title="窄口被堵，没有可用旁路";desc="窄口 / 另一次试验，未与前段拼接轨迹"
            rate=f"{cap/8:.1f}×" if u<1 else "终态停帧"
        label(p,74,62,"移动机器人   /   第 6 版",31,CYAN,65)
        label(p,71,149,title,69,INK,73);label(p,1570,82,desc,32,SUB)
        label(p,1570,141,"固定占道轨迹回放    ·    "+rate,33,INK,60)
        line(p,(72,183),(2485,183),EDGE,2)
        if not alt:
            self.map(p,72,212,1180,1008,tracks[0],times[0],"01  停车等待",ORANGE,A)
            self.map(p,1282,212,1203,1008,tracks[1],times[1],"02  允许重新规划",CYAN,B)
            note="比较同一仿真时刻；原策略结束后，其轨迹与时钟停在终态。"
        else:
            self.map(p,72,212,1400,1008,2,times[0],"03  窄口 · 允许重新规划",ORANGE,A)
            sc,m,rows=self.b[2];i,r=sample(self.b[2],times[0])
            rect(p,1500,212,985,1008,PANEL,EDGE,2,16)
            label(p,1550,301,"窄口试验记录",52,INK,70)
            label(p,1550,395,"仿真时刻",34,SUB);label(p,2030,397,f"{times[0]:05.1f} 秒",50,ORANGE,70)
            label(p,1550,523,"前进速度指令",36,SUB);label(p,2010,524,f"{r['v']:.2f} m/s",48,INK,65)
            label(p,1550,656,"检查点完成数",36,SUB);label(p,2042,657,f"{completed(m,times[0])} / {len(sc['waypoints'])}",52,INK,65)
            line(p,(1550,733),(2430,733),EDGE,3)
            label(p,1550,830,("未找到可行旁路" if times[0]>=m["replans"][0]["time_s"] else ("已停车，等待重规划" if times[0]>=m["replans"][0]["observation_start_s"] else "正在接近窄口")),41,INK,68)
            label(p,1550,928,f"重规划检查：{m['replans'][0]['time_s']:.1f} 秒",36,SUB)
            label(p,1550,1080,"终态以仿真记录为准",30,SUB)
            note="窄口与转运区是两张地图。图中圆为固定模拟障碍物，方块为静态货架或墙体。"
        label(p,72,1295,note,35,INK,55)
        line(p,(72,1342),(2485,1342),EDGE,2);label(p,72,1401,"原生仿真回放  /  等比俯视图  /  位姿按采样间插值",29,SUB)
        label(p,1490,1401,"细线：本段重规划路线　粗线：已走轨迹",29,CYAN,62)
    def map(self,p,x,y,w,h,j,t,ttl,accent,trackcol):
        sc,m,rows=self.b[j];i,r=sample(self.b[j],t)
        rect(p,x,y,w,h,PANEL,EDGE,2,13)
        label(p,x+40,y+82,ttl,47,accent,70);label(p,x+w-225,y+82,f"{t:05.1f} s",39,INK,65)
        x0,y0,x1,y1=sc["bounds"];top=y+130; dh=h-320;dw=w-158
        s=min(dw/(x1-x0),dh/(y1-y0));sx=x+(w-s*(x1-x0))/2; sy=top+(dh-s*(y1-y0))/2
        def xy(a,b): return (sx+(a-x0)*s,sy+(y1-b)*s)
        rect(p,sx,sy,(x1-x0)*s,(y1-y0)*s,MAP)
        for k in range(math.ceil(x0),math.floor(x1)+1):line(p,xy(k,y0),xy(k,y1),"#ced8d0",1.3)
        for k in range(math.ceil(y0),math.floor(y1)+1):line(p,xy(x0,k),xy(x1,k),"#ced8d0",1.3)
        for a,b,c,d in sc["shelves"]:
            left,tt=xy(a,d);rect(p,left,tt,(c-a)*s,(d-b)*s,"#74878b","#647a7d",1,2)
        for z,(a,b) in enumerate(sc["waypoints"],1):
            px,py=xy(a,b);done=completed(m,t)>=z
            dot(p,px,py,15,trackcol if done else MAP,trackcol,3)
            label(p,px-7,py+8,z,22,"#ffffff" if done else trackcol,70,True)
        ev=(m.get("replans") or [None])[0]
        if ev and t+1e-8>=ev["time_s"]:
            l,b,rt,tt=ev["observed_box_m"]; xx,yy=xy(l,tt)
            p.setBrush(C.Qt.NoBrush);p.setPen(G.QPen(color("#ad4c2c"),2,C.Qt.DashLine));p.drawRect(C.QRectF(xx,yy,(rt-l)*s,(tt-b)*s))
            if completed(m,t)<1:
                polyline(p,[xy(a,b) for a,b in ev.get("path_m",[])],"#8a5d93",4)
        ox,oy=xy(r["obstacle_x"],r["obstacle_y"]);dot(p,ox,oy,sc["moving_radius"]*s,"#dd793e",A,3)
        pts=[xy(q["x"],q["y"]) for q in rows[:i+1]]+[xy(r["x"],r["y"])]
        polyline(p,pts,trackcol,5)
        px,py=pts[-1];rr=sc["robot_radius"]*s
        dot(p,px,py,rr,trackcol,"#f9fbef",2.5)
        dx,dy=math.cos(r["yaw"]),-math.sin(r["yaw"])
        line(p,(px,py),(px+dx*rr,py+dy*rr),"#fff4cc",3)
        state=STATE.get(r["state"],"跟踪路线" if "track" in r["state"] else r["state"])
        label(p,x+43,y+h-111,state,43,accent,68)
        label(p,x+43,y+h-44,f"检查点 {completed(m,t)} / {len(sc['waypoints'])}",31,INK,60)
        label(p,x+w-365,y+h-44,f"指令  {r['v']:.2f} m/s",30,SUB,55)
class Window(W.QWidget):
    def __init__(self, replay):
        super().__init__()
        self.replay, self.n, self.frozen = replay, 0, False
        self.setWindowTitle("固定占道对照回放")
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
    at |= {17 * FPS, 16 * FPS, 25 * FPS}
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
