"""可编辑的展台和两名主角。单位米；车体、行人圆盘依地图半径绘制。"""
import bpy, math
from math import pi,sin,cos
from mathutils import Vector

def mat(n,c):
    m=bpy.data.materials.new(n); m.diffuse_color=(*c,1); return m
black=mat('胎面 / 橡胶',(.022,.031,.040));graph=mat('深灰粉末漆',(.07,.088,.103))
base=mat('地面 / 煤灰',(.085,.112,.120));grain=mat('地面拼缝',(.12,.156,.161))
cream=mat('底盘 / 暖白',(.83,.81,.675));brass=mat('细节 / 黄铜',(.80,.48,.15));red=mat('车鼻 / 朱红',(.76,.08,.032))
metal=mat('拉丝铝',(.54,.595,.59));teal=mat('观察 / 青绿',(.045,.62,.54));dim=mat('雷达镜窗',(.035,.135,.16))
orange=mat('行人 / 信号橙',(.97,.295,.047));sand=mat('头部 / 浅陶',(.75,.55,.37)); navy=mat('工装 / 海蓝',(.085,.18,.23))
shadow=mat('近地阴影',(.046,.062,.066));shelf=mat('货架 / 青灰',(.122,.178,.186))
def link(o,n,m=None,p=None):
    o.name=n
    if m:o.data.materials.append(m)
    if p:o.parent=p
    return o
def null(n):
    o=bpy.data.objects.new(n,None);bpy.context.collection.objects.link(o);o.empty_display_size=.10;return o
def bevel(o,w):
    if w:
        b=o.modifiers.new('倒角','BEVEL');b.width=w;b.segments=3
        o.modifiers.new('面法线','WEIGHTED_NORMAL')
    return o
def box(n,loc,dims,m,p=None,b=.0):
    bpy.ops.mesh.primitive_cube_add(size=1,location=loc);o=bpy.context.object
    for vert in o.data.vertices:
        for i,d in enumerate(dims):vert.co[i]*=d
    return bevel(link(o,n,m,p),b)
def cyl(n,loc,r,d,m,p=None,ax=None,N=32):
    bpy.ops.mesh.primitive_cylinder_add(vertices=N,radius=r,depth=d,location=loc);o=link(bpy.context.object,n,m,p)
    if ax: o.rotation_euler=ax
    for f in o.data.polygons:f.use_smooth=len(f.vertices)==4
    return o
def ball(n,loc,scale,m,p=None):
    bpy.ops.mesh.primitive_uv_sphere_add(segments=16,ring_count=10,radius=1,location=loc)
    o=link(bpy.context.object,n,m,p);o.scale=scale
    for f in o.data.polygons:f.use_smooth=True
    return o
def rod(n,a,b,r,m,p=None):
    a,b=Vector(a),Vector(b);d=b-a
    o=cyl(n,(a+b)/2,r,d.length,m,p,N=12);o.rotation_mode='QUATERNION';o.rotation_quaternion=d.to_track_quat('Z','Y');return o
def ring(n,loc,r,w,m,p=None):
    bpy.ops.mesh.primitive_torus_add(location=loc,major_segments=56,minor_segments=6,major_radius=r,minor_radius=w)
    return link(bpy.context.object,n,m,p)
def robot(radius):
    root=null('巡检车｜轨迹中的车心')
    root['圆形碰撞半径_m']=radius
    # 底盘朝局部正 X；轮轴沿 Y。质感造型不表示已装配硬件。
    sh=cyl('底盘下影',(-.008,0,.004),.236,.002,shadow,root);sh.scale=(1,.81,1)
    box('下部铝架',(0,0,.116),(.37,.295,.124),graph,root,.035)
    box('上盖 / 浅杏',(-.008,0,.189),(.375,.298,.072),cream,root,.027)
    box('车头红带',(.166,0,.17),(.042,.272,.08),red,root,.013)
    for sy in [-1,1]:
        axis=(pi/2,0,0);y=sy*.157
        cyl('橡胶驱动轮',(0,y,.094),.092,.037,black,root,axis)
        cyl('阳极轮毂',(0,sy*.179,.094),.068,.008,metal,root,axis)
        cyl('轮心',(0,sy*.184,.094),.045,.01,graph,root,axis)
        for j in range(5):
            a=2*pi*j/5
            cyl('轮毂紧固件',(.034*cos(a),sy*.191,.094+.034*sin(a)),.005,.005,brass,root,axis,N=8)
        box('前灯',(.188,sy*.093,.182),(.006,.053,.013),cream,root,.002)
    for y in [-.060,.060]:
        for x in [-.129,-.107,-.085]:box('散热沟',(x,y,.227),(.008,.065,.003),graph,root,.002)
    for x,y in [(-.140,-.115),(-.140,.115),(.136,-.112),(.136,.112)]:
        cyl('上盖螺栓',(x,y,.227),.007,.003,brass,root,N=10)
    for z,r,h,m in [(.234,.057,.021,graph),(.258,.051,.033,dim),(.283,.052,.017,metal),(.295,.039,.008,red)]:
        cyl('激光测距头',(.064,0,z),r,h,m,root)
    return root
def person(radius):
    root=null('行人｜世界真值（仅用于绘图）');root['模型占用半径_m']=radius
    # 不做拟真步态测量；上身随世界圆心，脚步的摆动只示意位移。
    outline=ring('圆形占用边缘',(0,0,.008),radius,.006,orange,root)
    feet=[]
    for i,y in enumerate([-.076,.076]):
        foot=null('左脚' if i==0 else '右脚');foot.parent=root;foot.location.y=y;feet.append(foot)
        box('工靴',(.018,0,.044),(.177,.075,.084),black,foot,.024)
        rod('裤管',(0,0,.078),(-.004,0,.46),.055,navy,foot)
    box('裤腰',(-.006,0,.47),(.170,.245,.115),navy,root,.035)
    c=ball('工装外套',(-.018,0,.68),(.125,.172,.239),orange,root)
    for z in [.60,.655]:
        band=ring('反光腰条',(-.018,0,z),1,.026,cream,root)
        band.scale=(.114 if z==.60 else .123,.158 if z==.60 else .169,.25)
    for y in [-.165,.165]:
        rod('外套袖',(0,y*.77,.79),(.012,y,.566),.048,orange,root)
        ball('手套',(.012,y,.54),(.045,.04,.056),sand,root)
    cyl('衣领',(0,0,.89),.066,.08,graph,root)
    ball('面部',(.006,0,.984),(.097,.086,.109),sand,root)
    ball('工程帽',(0,0,1.053),(.105,.099,.085),cream,root)
    brim=cyl('帽檐',(.017,0,1.044),.115,.017,cream,root);brim.scale.y=.92
    return root,feet
def build_floor(scene):
    l,b,r,t=scene['bounds'];cx=(l+r)/2;cy=(b+t)/2
    box('展台 / 大面积背景',(cx,cy,-.129),(75,75,.20),base)
    for i in range(math.floor(l)-3,math.ceil(r)+4):
        box('纵向拼缝',(i,cy,-.025),(.009,t-b+7,.004),grain)
    for j in range(math.floor(b)-3,math.ceil(t)+4):
        box('横向拼缝',(cx,j,-.024),(r-l+7,.009,.004),grain)
    for j,(x1,y1,x2,y2) in enumerate(scene['shelves']):
        w,h=x2-x1,y2-y1;u,v=(x1+x2)/2,(y1+y2)/2
        # 半开货架只占地图矩形本身。
        for z in [.05,.36]:
            box('货架层板',(u,v,z),(w,h,.050),shelf,b=.015)
        for x in [x1+.04,x2-.04]:
            for y in [y1+.04,y2-.04]:box('货架立柱',(x,y,.17),(.045,.045,.35),metal,b=.005)
        count=max(1,min(4,int(w/.65)))
        for j in range(count):
            each=w/count;ww=min(each*.68,.52);hh=min(h*.68,.48)
            x=x1+(j+.5)*each
            box('周转箱',(x,v,.482),(ww,hh,.19),graph,b=.014)
            box('箱盖',(x,v,.582),(ww+.012,hh+.012,.025),shelf,b=.005)
