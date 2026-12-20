"""计时展台。槽、表针和车都是可选取的几何体，不是 RViz 截图或实物模型。"""
import bpy, math
from math import pi, sin, cos
from mathutils import Vector

def mat(n,c,metal=0):
    m=bpy.data.materials.new(n); m.diffuse_color=(*c,1); m.metallic=metal; m.roughness=.32; return m
chalk=mat('瓷白上盖',(.72,.77,.64)); linen=mat('亚麻铭板',(.78,.68,.48))
body=mat('蓝黑铸铝',(.039,.095,.104),.22); edge=mat('石墨胶圈',(.022,.030,.027)); table=mat('青灰滚边',(.11,.19,.19))
floor=mat('青墨背景',(.065,.105,.108)); dark=mat('窗口阴影',(.032,.064,.065))
mint=mat('已到 / 玉绿',(.26,.70,.46)); orange=mat('观察 / 琥珀',(.97,.36,.075)); und=mat('未到 / 焦褐',(.18,.13,.082))
brass=mat('发丝黄铜',(.65,.45,.20),.32); steel=mat('车削银铝',(.47,.53,.50),.28); pearl=mat('釉光',(.89,.91,.78))
def obj(o,n,m=None,p=None):
    o.name=n
    if m:o.data.materials.append(m)
    if p:o.parent=p
    return o
def empty(n,p=None):
    o=bpy.data.objects.new(n,None);bpy.context.collection.objects.link(o);o.empty_display_size=.12
    return obj(o,n,p=p)
def bevel(o,w):
    if w:
        q=o.modifiers.new('倒圆','BEVEL');q.width=w;q.segments=3
        q=o.modifiers.new('整面法线','WEIGHTED_NORMAL')
    return o
def box(n,loc,ds,m,p=None,b=0):
    bpy.ops.mesh.primitive_cube_add(size=1,location=loc);o=bpy.context.object
    for v in o.data.vertices:
        for i in range(3):v.co[i]*=ds[i]
    return bevel(obj(o,n,m,p),b)
def cyl(n,loc,r,h,m,p=None,axis=None,seg=48,b=.0):
    bpy.ops.mesh.primitive_cylinder_add(vertices=seg,radius=r,depth=h,location=loc);o=obj(bpy.context.object,n,m,p)
    for f in o.data.polygons:f.use_smooth=len(f.vertices)==4
    if axis:o.rotation_euler=axis
    return bevel(o,b)
def text3(n,t,loc,size,m,p=None):
    c=bpy.data.curves.new(n,'FONT');c.body=t;c.align_x='CENTER';c.align_y='CENTER';c.size=size;c.extrude=.002;c.resolution_u=6
    o=bpy.data.objects.new(n,c);bpy.context.collection.objects.link(o);o.location=loc;return obj(o,n,m,p)
def line(n,a,b,r,m,p=None):
    a,b=Vector(a),Vector(b);v=b-a;o=cyl(n,(a+b)/2,r,v.length,m,p,seg=10);o.rotation_mode='QUATERNION';o.rotation_quaternion=v.to_track_quat('Z','Y');return o
def parts():
    box('无缝摄影棚（造型）',(0,0,-.56),(180,180,.5),floor)
    box('计时台 / 浮动外框',(0,.20,-.16),(6.5,3.2,.29),body,b=.11)
    box('实验台 / 上面板',(0,.20,-.008),(6.43,3.13,.12),table,b=.075)
    for x in [-2.98,2.98]:
        for y in [-1.17,1.55]:
            cyl('计时台固定螺钉',(x,y,.061),.046,.024,steel,b=.006)
            box('螺帽槽口',(x,y,.076),(.048,.009,.003),body)
    # 车所在的局部试验台，刻线只用来辨别车是否动，不标为实物刻度。
    box('浅槽车道',(-1.28,.40,.054),(3.21,1.48,.06),dark,b=.052)
    for y in [-.235,1.035]:
        box('侧缘导轨',(-1.28,y,.093),(3.1,.034,.034),brass,b=.008)
    for i in range(29):
        x=-2.72+.101*i
        box('局部行程线 %02d'%i,(x,-.24,.115),(.009,.088 if i%5==0 else .047,.005),pearl)
    base=empty('车体 / 仿真记录的位移局部放大模型')
    box('电池护板',(0,0,.30),(1.19,.77,.32),body,base,.093)
    box('车壳瓷层',(-.025,0,.48),(1.31,.81,.20),chalk,base,.068)
    box('车鼻 / 琥珀',( .562,0,.426),(.112,.784,.15),orange,base,.032)
    box('扫描头隔振板',(.235,0,.595),(.40,.399,.056),body,base,.054)
    for z,r,h,m in [(.643,.158,.054,steel),(.695,.148,.074,dark),(.752,.157,.041,brass),(.785,.12,.02,chalk)]:
        cyl('扫描测头',(.237,0,z),r,h,m,base,b=.006)
    for j in range(4):
        box('电机散热槽',(-.462+j*.072,.0,.584),(.025,.33,.009),dark,base,.005)
    for xx in [-.52,.46]:
        for yy in [-.32,.32]:cyl('壳体十字螺钉',(xx,yy,.584),.02,.009,steel,base,seg=12)
    wheels=[];wheel_r=.264
    for side in [-1,1]:
        wr=empty('近侧车轮 / 圆周位置' if side<0 else '远侧车轮 / 圆周位置',base);wr.location=(0,side*.449,.267);wheels.append(wr)
        cyl('胎肩',(0,0,0),wheel_r,.119,edge,wr,(pi/2,0,0),64,.013)
        cyl('车轮外沿',(0,side*.063,0),.207,.022,steel,wr,(pi/2,0,0),60,.008)
        cyl('轮毂内盘',(0,side*.077,0),.170,.017,body,wr,(pi/2,0,0),60,.007)
        cyl('轴端',(0,side*.09,0),.064,.035,brass,wr,(pi/2,0,0),40,.009)
        for j in range(5):
            a=(j/5)*2*pi
            cyl('轮毂螺钉',(.117*cos(a),side*.093,.117*sin(a)),.016,.019,steel,wr,(pi/2,0,0),14)
        box('轮位标记 / 朱线',(.0,side*.091,.168),(.027,.018,.069),orange,wr,.005)
    for y in [-.277,.277]:
        box('前灯',(.642,y,.488),(.012,.103,.029),pearl,base,.008)
    # 三个扫描触点：凸起玉绿按钮=本拍已配对；凹槽内没有按钮=等待。
    box('配对触点 / 三槽同轴壳',(0,-.835,.157),(3.12,.80,.208),body,b=.09)
    lamps=[]
    for j,xx in enumerate([-.96,0,.96]):
        cyl('触点 %d / 铜圈'%(47+j),(xx,-.845,.27),.257,.061,brass,seg=64,b=.015)
        cyl('触点凹口',(xx,-.845,.304),.206,.025,dark,seg=64,b=.006)
        lamp=empty('配对 %d / 信号入槽'%(47+j));lamp.location=(xx,-.845,0)
        cyl('信号芯',(0,0,.362),.187,.08,mint,lamp,seg=64,b=.022)
        text3('步号 %d'%(47+j),str(47+j),(0,0,.408),.177,body,lamp)
        lamps.append(lamp)
    # 两表为源秒增量与等待墙钟增量，各用一个刻度盘，范围由图签明确。
    hands=[]
    for j,yy in enumerate([-.175,1.015]):
        x=2.16
        cyl('计时外壳',(x,yy,.132),.569,.141,body,seg=72,b=.024)
        cyl('黄铜表圈',(x,yy,.216),.517,.052,brass,seg=72,b=.014)
        cyl('釉面刻度',(x,yy,.249),.480,.032,chalk,seg=72,b=.007)
        for k in range(32):
            a=2*pi*k/32;ll=.084 if k%4==0 else .038
            m=box('钟面刻线',(x+(.430-ll/2)*sin(a),yy+(.430-ll/2)*cos(a),.271),(.022 if k%4==0 else .012,ll,.008),body)
            m.rotation_euler.z=-a
        hand=empty('仿真钟指针' if j==0 else '等待墙钟指针')
        hand.location=(x,yy,.282)
        box('有棱表针',(0,.167,.008),(.036,.342,.027),mint if j==0 else orange,hand,.011)
        cyl('针帽',(0,0,.039),.048,.022,body,hand,seg=36,b=.007);hands.append(hand)
    # 扫描是否实际送入队列的图示，非消息负载或物理激光。
    pulse=empty('第49拍 / 到达脉冲');pulse.location=(.96,-.845,.287)
    bpy.ops.mesh.primitive_torus_add(major_segments=80,minor_segments=8,major_radius=.254,minor_radius=.018)
    ring=obj(bpy.context.object,'发布成功回波环',mint,pulse)
    for yy in [-.28,1.45]:
        for xx in [.57,.65,.73,.81]:
            cyl('饰钉',(xx,yy,.066),.012,.02,brass,seg=10)
    return base,wheels,lamps,hands,pulse
