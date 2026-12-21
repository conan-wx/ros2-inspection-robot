"""货架对位工位。几何件均在本文件建立，无外部模型。"""
import bpy,math
from math import sin,cos,pi
from mathutils import Vector
def material(name,rgb,met=0):
    m=bpy.data.materials.new(name);m.diffuse_color=(*rgb,1);m.metallic=met;m.roughness=.34;return m
ocean=material('青钢框架',(.043,.113,.16),.22); blue=material('底盘群青',(.06,.24,.37),.18)
ceramic=material('瓷白加强筋',(.78,.78,.68)); black=material('橡胶和孔隙',(.023,.033,.04))
silver=material('铣削银边',(.49,.58,.58),.42); gold=material('阳极黄铜',(.74,.44,.13),.36)
orange=material('目标 / 柑橙',(.95,.32,.047)); cold=material('航向 / 冰青',(.18,.84,.86))
green=material('签收 / 豆绿',(.36,.77,.46)); grey=material('水泥灰',(.195,.238,.245))
ivory=material('温白印字',(.85,.78,.59)); tan=material('箱体纸褐',(.51,.35,.22)); floor=material('摄影棚',(.075,.116,.137))
def obj(o,name,m=None,parent=None):
    o.name=name
    if m:o.data.materials.append(m)
    if parent:o.parent=parent
    return o
def empty(n,parent=None):
    q=bpy.data.objects.new(n,None);bpy.context.collection.objects.link(q);q.empty_display_size=.12;return obj(q,n,None,parent)
def finish(o,b):
    if b:
        v=o.modifiers.new('加工倒角','BEVEL');v.width=b;v.segments=3
        v=o.modifiers.new('整面法线','WEIGHTED_NORMAL')
    return o
def box(n,p,s,m,h=None,b=.0,rz=0):
    bpy.ops.mesh.primitive_cube_add(size=1,location=p);o=bpy.context.object
    for v in o.data.vertices:
        for j in range(3):v.co[j]*=s[j]
    o.rotation_euler[2]=rz;return finish(obj(o,n,m,h),b)
def cylinder(n,p,r,z,m,h=None,axis=None,seg=48,b=0):
    bpy.ops.mesh.primitive_cylinder_add(vertices=seg,radius=r,depth=z,location=p);o=bpy.context.object
    if axis:o.rotation_euler=axis
    for f in o.data.polygons:f.use_smooth=len(f.vertices)==4
    return finish(obj(o,n,m,h),b)
def line(n,a,b,r,m,parent=None):
    a,b=Vector(a),Vector(b);d=b-a;o=cylinder(n,(a+b)/2,r,d.length,m,parent,seg=10);o.rotation_mode='QUATERNION';o.rotation_quaternion=d.to_track_quat('Z','Y');return o
def slab(n,xy,z,m,h=None,depth=.015):
    N=len(xy);v=[(x,y,z+dz) for dz in [0,depth] for x,y in xy];faces=[list(range(N-1,-1,-1)),list(range(N,2*N))]+[(j,(j+1)%N,(j+1)%N+N,j+N) for j in range(N)]
    mesh=bpy.data.meshes.new(n);mesh.from_pydata(v,[],faces);mesh.update();o=bpy.data.objects.new(n,mesh);bpy.context.collection.objects.link(o);return obj(o,n,m,h)
def band(n,r0,r1,amin,amax,z,m,h=None):
    a=[(amin+(amax-amin)*j/32)*pi/180 for j in range(33)]
    return slab(n,[(r1*cos(i),r1*sin(i)) for i in a]+[(r0*cos(i),r0*sin(i)) for i in a[::-1]],z,m,h)
def make():
    box('无缝背景',(0,0,-.38),(120,120,.40),floor)
    box('工位外框',(.05,.14,-.133),(5.99,4.65,.18),ocean,b=.12);box('试验地台',(.05,.14,-.05),(5.91,4.58,.10),grey,b=.09)
    # XY原点为第一巡检点。下方地面刻度与货架是解释造型，非原地图高精度数字孪生。
    for x in [-2.4,-1.6,-.8,0,.8,1.6,2.4]:box('地面接缝',(x,0,.003),(.009,4.30,.004),ocean)
    for y in [-1.6,-.8,0,.8,1.6]:box('横向接缝',(0,y,.005),(5.57,.009,.004),ocean)
    for j in [-1,1]:
        box('地板定位十字',(j*.125,0,.011),(.18,.021,.01),ivory)
        box('地板定位十字',(0,j*.125,.011),(.021,.18,.01),ivory)
    # 货架末端的出厂标牌面对车辆，箭头的长轴是目标航向。
    for y in [-1.46,1.46]:
        for x in [1.83,2.54]:
            box('货架立柱',(x,y,.68),(.11,.13,1.35),ocean,b=.014)
            box('立柱底脚',(x,y,.06),(.27,.26,.12),gold,b=.012)
            for z in [.3,.48,.66,.84,1.02]:box('立柱槽孔',(x-.057,y,z),(.005,.021,.053),black)
        box('端框横梁',(2.18,y,.75),(.72,.075,.10),silver,b=.008)
    for z in [.27,1.28]:
        box('层板',(2.19,0,z),(.88,3.1,.07),silver,b=.02)
        box('层板前卷边',(1.735,0,z),(.065,3.14,.12),orange,b=.012)
    for y in [-.99,-.33,.33,.99]:
        box('封口箱',(2.15,y,.536),(.62,.56,.45),tan,b=.015)
        box('封箱带',(2.15,y,.772),(.07,.565,.014),gold)
        box('箱签',(1.832,y,.53),(.008,.17,.085),ivory,b=.005)
    box('瞄准标牌',(1.686,0,.96),(.064,.70,.51),ocean,b=.03)
    box('标牌白面',(1.647,0,.96),(.015,.61,.42),ivory,b=.013)
    box('目标橙竖线',(1.630,0,.96),(.016,.062,.40),orange)
    box('标牌十字',(1.636,0,.96),(.012,.33,.025),orange)
    # 投影角尺随车心平移，但不随车身转。目标正向恒为局部 +X。
    dial=empty('角尺 / 车心投影')
    for a in range(-180,180,5):
        u=a*pi/180;L=.12 if a%30==0 else .072 if a%10==0 else .039
        box('方位刻纹 %d'%a,((1.05-L/2)*cos(u),(1.05-L/2)*sin(u),.023),(L,.012,.013),ivory if a%30==0 else silver,dial,b=.002,rz=u)
    for a in [-179,-89,1,91]:band('角尺细环',1.08,1.094,a,a+87,.018,silver,dial)
    band('目标允许扇区 / 左右各五度',.73,1.13,-5,5,.043,orange,dial)
    for a in [-5,5]:
        u=a*pi/180;box('五度界线',(.97*cos(u),.97*sin(u),.073),(.41,.013,.012),ivory,dial,rz=u)
    slab('目标正向尖标',[(1.08,-.075),(1.30,0),(1.08,.075)],.059,orange,dial)
    # 原创巡检底盘造型。青色船首/尺针表示仿真 odom 航向，不代表实有指针。
    car=empty('车体 / 实际车心与航向')
    box('电池箱',(0,0,.295),(.86,.73,.31),black,car,.073)
    box('不锈钢防护圈',(0,0,.404),(1.09,.84,.105),silver,car,.047)
    box('群青上盖',(-.016,0,.478),(1.038,.80,.175),blue,car,.062)
    box('舱盖浅色面板',(-.118,0,.57),(.57,.65,.060),ceramic,car,.032)
    box('前缘防撞条',(.511,0,.418),(.066,.67,.123),ocean,car,.018)
    for y in [-.263,.263]:
        box('车头灯',(.547,y,.45),(.025,.154,.045),cold,car,.009)
        for x in [-.34,.094]:cylinder('机盖螺钉',(x,y,.605),.024,.017,black,car,seg=16)
    for i in range(5): box('散热条',(-.32+i*.049,0,.61),(.021,.25,.016),ocean,car,b=.004)
    for z,r,h,m in [(.60,.168,.073,black),(.66,.155,.075,gold),(.712,.154,.043,blue),(.743,.11,.022,ceramic)]:cylinder('扫描头',(.257,0,z),r,h,m,car,b=.006)
    for y in [-.39,.39]:
        cylinder('驱动轮',(0,y,.257),.244,.128,black,car,(pi/2,0,0),64,.018)
        cylinder('轮毂',(0,y*1.169,.257),.173,.015,silver,car,(pi/2,0,0),40)
        cylinder('轴端',(0,y*1.199,.257),.098,.025,blue,car,(pi/2,0,0),40)
    box('车尾防擦条',(-.527,0,.437),(.052,.602,.08),ocean,car,.017)
    indicator=empty('车头青针 / 对照目标橙区',dial)
    slab('航向读数箭头',[(.575,-.026),(.903,-.026),(.903,-.087),(1.071,0),(.903,.087),(.903,.026),(.575,.026)],.089,cold,indicator)
    # 九格验收灯按控制器的连续合格时间回放，不是实际硬件灯。
    box('货架顶部 / 九格时间尺',(2.14,0,1.356),(.46,2.06,.09),ocean,b=.033)
    lamps=[]
    for j in range(9):
        y=(j-4)*.214
        cylinder('九格灯座 %d'%(j+1),(2.14,y,1.411),.084,.027,black,seg=32,b=.007)
        lamps.append(cylinder('连续合格观测 %d'%(j+1),(2.14,y,1.432),.073,.034,green,seg=32,b=.009))
    return car,dial,indicator,lamps
