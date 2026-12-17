#!/usr/bin/env python3
"""原生 Qt 回放器。窗口和录像调用同一个 draw()，不缩放截图。"""
import argparse, bisect, csv, json, math, os, subprocess, sys
from pathlib import Path
from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W
D=Path(__file__).resolve().parents[2]
SC=D/'程序源码/inspection_patrol/inspection_patrol/scene.json'
TR=D/'试验结果/巡检/轨迹.csv'
sys.path.insert(0,str(D/'程序源码/inspection_patrol'))
from inspection_patrol.core import RANGES,scan
K={'bg':'#eff2f0','paper':'#f9faf7','ink':'#172c30','muted':'#50666a','line':'#c7d0c8','grid':'#dce3dc','accent':'#00746f','mint':'#3d9e97','rack':'#566768','orange':'#aa482a','white':'#ffffff'}
def color(x):return G.QColor(K.get(x,x))
def font(size,weight=50,mono=False):
    v=G.QFont('DejaVu Sans Mono' if mono else 'Noto Sans CJK SC');v.setPixelSize(size);v.setWeight(weight);return v
def label(p,x,y,s,size=33,fg='ink',weight=50,mono=False):
    p.setFont(font(size,weight,mono));p.setPen(color(fg));p.drawText(C.QPointF(x,y),str(s))
def pen(fg,n=2,style=C.Qt.SolidLine):
    k=G.QPen(color(fg),n,style);k.setCapStyle(C.Qt.RoundCap);k.setJoinStyle(C.Qt.RoundJoin);return k
def line(p,a,b,fg='line',n=2,style=C.Qt.SolidLine):
    p.setPen(pen(fg,n,style));p.drawLine(C.QPointF(*a),C.QPointF(*b))
def rect(p,x,y,w,h,fill,edge=None,width=2,r=0):
    p.setPen(pen(edge,width) if edge else C.Qt.NoPen);p.setBrush(color(fill));p.drawRoundedRect(C.QRectF(x,y,w,h),r,r)
def dot(p,x,y,r,fill,edge=None,width=2):
    p.setBrush(color(fill));p.setPen(pen(edge,width) if edge else C.Qt.NoPen);p.drawEllipse(C.QPointF(x,y),r,r)
def polyline(p,points,fg,width):
    if len(points)<2:return
    k=G.QPainterPath();k.moveTo(*points[0]);[k.lineTo(*v) for v in points[1:]]
    p.setPen(pen(fg,width));p.setBrush(C.Qt.NoBrush);p.drawPath(k)
def load(sc,tr):
    a=json.loads(Path(sc).read_text()); rows=list(csv.DictReader(Path(tr).open()))
    if len(rows)<2:raise ValueError('轨迹至少需要两条记录')
    for r in rows:
        for k in ('t','x','y','yaw','v','w','obstacle_x','obstacle_y','clearance','waypoint'):
            try:r[k]=float(r[k])
            except (ValueError,TypeError):r[k]=float('nan')
    assert all(r['t']<s['t'] for r,s in zip(rows,rows[1:])), '时间戳须严格递增'
    return a,rows
class Viewer(W.QWidget):
    def __init__(self,sc,rows,speed):
        super().__init__();self.sc=sc;self.rows=rows;self.times=[r['t'] for r in rows];self.speed=speed;self.t=0.;self.paused=False
        self.setWindowTitle('巡检轨迹回放');self.resize(1280,720);self.clock=C.QElapsedTimer();self.timer=C.QTimer(self);self.timer.timeout.connect(self.advance)
        self.states={'TRACKING':'行驶','TIMEOUT':'超时','COLLISION':'接触','DRIVE':'行驶','TRACK':'跟踪','WAIT':'等待','BLOCKED':'受阻','STOP':'停车','DONE':'完成','DWELL':'检查','INSPECT':'检查','MOVE':'行驶','GOAL':'到点','YIELD':'让行','TURN':'转向','HOLD':'等待','FOLLOW':'跟踪','WAIT_CLEAR':'等待通行','INSPECTING':'检查','FINISHED':'完成','COMPLETE':'完成','WAIT_OBSTACLE':'避障等待','TURNING':'转向','DRIVING':'行驶','CRUISE':'行驶'}
    def play(self):self.clock.start();self.timer.start(25)
    def advance(self):
        dt=self.clock.restart()/1000.
        if not self.paused:self.t=min(self.times[-1],self.t+dt*self.speed);self.update()
    def keyPressEvent(self,e):
        if e.key()==C.Qt.Key_Space:self.paused=not self.paused
        elif e.key()==C.Qt.Key_Home:self.t=self.times[0]
        elif e.key() in (C.Qt.Key_Left,C.Qt.Key_Right):self.t=max(self.times[0],min(self.times[-1],self.t+(1 if e.key()==C.Qt.Key_Right else -1)));self.update()
    def paintEvent(self,e):
        p=G.QPainter(self);p.fillRect(self.rect(),color('bg'));ratio=min(self.width()/2560,self.height()/1440)
        p.translate((self.width()-2560*ratio)/2,(self.height()-1440*ratio)/2);p.scale(ratio,ratio);self.draw(p,self.t);p.end()
    def draw(self,p,t):
        p.setRenderHint(G.QPainter.Antialiasing,True);p.fillRect(C.QRectF(0,0,2560,1440),color('bg'))
        i=max(0,bisect.bisect_right(self.times,t+1e-8)-1);r=self.rows[i];sc=self.sc
        label(p,80,92,'仓内巡检',65,'ink',70);label(p,402,88,'差速底盘  /  原生轨迹回放',36,'muted')
        label(p,2046,85,'仿真时间',32,'muted');label(p,2235,88,f'{r["t"]:06.2f} s',42,'ink',65,True)
        line(p,(80,126),(2480,126),'ink',2)
        rect(p,80,170,1660,1075,'paper','line',2,12);label(p,127,243,'平面位置',42,'ink',65);label(p,1355,240,'坐标单位：米',27,'muted')
        x0,y0,z=186,1158,112.5
        # 等比例坐标；场景以 x / y 米表示。
        xmin,ymin,xmax,ymax=sc['bounds']; z=min(1468/(xmax-xmin),860/(ymax-ymin));x0=210;y0=1158
        def world(x,y):return (x0+(x-xmin)*z,y0-(y-ymin)*z)
        left,top=world(xmin,ymax);right,bottom=world(xmax,ymin)
        rect(p,left,top,right-left,bottom-top,'#eef3ee','ink',3)
        for xx in range(math.ceil(xmin),math.floor(xmax)+1):
            xx0,yy=world(xx,ymin);line(p,(xx0,top+2),(xx0,bottom-2),'grid',1);label(p,xx0-8,bottom+35,xx,24,'muted',50,True)
        for yy in range(math.ceil(ymin),math.floor(ymax)+1):
            xx,yy0=world(xmin,yy);line(p,(left+2,yy0),(right-2,yy0),'grid',1);label(p,left-44,yy0+8,yy,24,'muted',50,True)
        for xa,ya,xb,yb in sc['shelves']:
            xx,yy=world(xa,yb);ww=(xb-xa)*z;hh=(yb-ya)*z
            rect(p,xx,yy,ww,hh,'#778787','rack',2,3)
            for ly in range(16,int(hh),32):line(p,(xx+3,yy+ly),(xx+ww-3,yy+ly),'#99a5a3',1)
        ros_x,ros_y=world(r['x'],r['y']);tail=[world(row['x'],row['y']) for row in self.rows[:i+1:2]]+[world(r['x'],r['y'])]
        polyline(p,tail,'white',10);polyline(p,tail,'accent',6)
        scan_values=scan((r['x'],r['y'],r['yaw']),(r['obstacle_x'],r['obstacle_y']),sc)
        for k,(a,le) in enumerate(zip(RANGES,scan_values)):
            if le>=7.99999:continue
            a+=r['yaw'];end=world(r['x']+le*math.cos(a),r['y']+le*math.sin(a))
            if k%10==0:line(p,(ros_x,ros_y),end,'#cbded2',1)
            dot(p,*end,2.4,'#408d81')
        wp=max(1,min(len(sc['waypoints']),int(r['waypoint'])))
        for n,(x,y) in enumerate(sc['waypoints'],1):
            xx,yy=world(x,y);dot(p,xx,yy,15,'paper','accent',3);dot(p,xx,yy,4,'accent');label(p,xx+20,yy-12,f'{n:02d}',24,'ink',70,True)
        if math.isfinite(r['obstacle_x']) and math.isfinite(r['obstacle_y']):
            ox,oy=world(r['obstacle_x'],r['obstacle_y']);dot(p,ox,oy,sc['moving_radius']*z,'#c56a4a','orange',3)
        rr=sc['robot_radius']*z;dot(p,ros_x,ros_y,rr,'#167f77','white',4)
        dx,dy=math.cos(r['yaw']),-math.sin(r['yaw']);line(p,(ros_x,ros_y),(ros_x+dx*rr*1.45,ros_y+dy*rr*1.45),'ink',5)
        rect(p,1780,170,700,1075,'paper','line',2,12);label(p,1840,243,'运行记录',42,'ink',65)
        nm=str(r['state']);state=self.states.get(nm.upper(),nm)
        label(p,1840,343,'当前状态',28,'muted');label(p,1840,419,state,51,'accent',70)
        label(p,1840,514,'目标检查点',28,'muted');label(p,1840,592,f'{wp:02d} / {len(sc["waypoints"]):02d}',60,'ink',60,True)
        for yy,v,u,k in [(690,r['v'],'m/s','车体线速度'),(840,r['w'],'rad/s','车体角速度'),(990,r['clearance'],'m','车身最小净距')]:
            line(p,(1840,yy-42),(2420,yy-42),'line',2);label(p,1840,yy+4,k,28,'muted');label(p,1840,yy+72,f'{v: .3f} {u}',46,'ink',55,True)
        label(p,1840,1150,'扫描点：按记录位姿重算',29,'muted');label(p,1840,1198,'120 束  /  3° 间隔',27,'muted')
        line(p,(80,1293),(2480,1293),'line',2)
        for x,col,txt in [(99,'accent','车体与已行路线'),(598,'orange','移动障碍物'),(1045,'rack','固定货架')]:
            dot(p,x,1356,10,col);label(p,x+25,1368,txt,30,'ink')
        label(p,1780,1368,'回放倍率',30,'muted');label(p,1950,1368,f'{self.speed:g}×',36,'ink',65,True)
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--scene',type=Path,default=SC);ap.add_argument('--trace',type=Path,default=TR);ap.add_argument('--video',type=Path);ap.add_argument('--poster',type=Path);ap.add_argument('--speed',type=float,default=2.0);ap.add_argument('--fps',type=int,default=24);a=ap.parse_args()
    if a.speed<=0 or a.fps<=0:ap.error('倍率和帧率须为正')
    if a.video or a.poster:os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
    app=W.QApplication(sys.argv[:1]);scene,rows=load(a.scene,a.trace);v=Viewer(scene,rows,a.speed)
    if not a.video and not a.poster:v.show();v.play();return app.exec_()
    img=G.QImage(2560,1440,G.QImage.Format_RGB32)
    def draw(t):
        pp=G.QPainter(img);v.draw(pp,t);pp.end()
    if a.poster:draw(v.times[-1]);assert img.save(str(a.poster))
    if a.video:
        cmd=['ffmpeg','-y','-hide_banner','-loglevel','error','-f','rawvideo','-pix_fmt','bgra','-s','2560x1440','-r',str(a.fps),'-i','pipe:0','-an','-c:v','libx264','-threads','2','-preset','veryfast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(a.video)]
        proc=subprocess.Popen(cmd,stdin=subprocess.PIPE);nf=math.ceil((v.times[-1]-v.times[0])*a.fps/a.speed)+1
        for n in range(nf):
            draw(min(v.times[-1],v.times[0]+n*a.speed/a.fps));ptr=img.constBits();ptr.setsize(img.sizeInBytes());proc.stdin.write(ptr)
        proc.stdin.close(); assert proc.wait()==0
if __name__=='__main__':sys.exit(main())
