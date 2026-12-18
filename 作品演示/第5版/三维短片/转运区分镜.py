"""在 Blender 4.3 中按两张地图的 ROS 轨迹重建五段镜头。"""
import argparse
import bisect
import bpy
import csv
import json
import math
import sys
from math import atan2, cos, pi, sin
from mathutils import Vector
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument("--save", type=Path, required=True)
args = parser.parse_args(sys.argv[sys.argv.index("--")+1:])
ROOT = Path(__file__).resolve().parents[3]
maps = ROOT / "程序源码/inspection_patrol/inspection_patrol"
result = ROOT / "试验结果"
sys.path.insert(0, str(maps.parent))
from inspection_patrol.core import scan, RANGES

bpy.ops.wm.read_factory_settings(use_empty=True)
s = bpy.context.scene
s.render.engine = "BLENDER_WORKBENCH"
s.render.resolution_x, s.render.resolution_y, s.render.resolution_percentage = 2560, 1440, 100
s.render.fps = 24
s.frame_start, s.frame_end = 1, 600
s.render.image_settings.file_format = "JPEG"
s.render.image_settings.quality = 90
s.display.render_aa = "FXAA"
s.view_settings.view_transform = "Standard"
s.view_settings.look = "None"
s.world = bpy.data.worlds.new("深灰摄影棚")
s.world.color = (.015, .022, .030)
shade = s.display.shading
shade.light, shade.studio_light = "STUDIO", "paint.sl"
shade.studiolight_rotate_z = .7
shade.color_type, shade.background_type = "MATERIAL", "WORLD"
shade.show_shadows, shade.shadow_intensity = False, .23
shade.show_cavity, shade.cavity_type = False, "SCREEN"
shade.curvature_ridge_factor, shade.curvature_valley_factor = .82, .44

def material(name, rgb, metallic=0.0, rough=.5):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = (*rgb, 1)
    mat.metallic, mat.roughness = metallic, rough
    return mat

graphite = material("深灰铝", (.057,.083,.109), .37)
tire = material("橡胶", (.026,.035,.041), .08)
blue = material("冰蓝", (.043,.57,.87), .30)
steel = material("细磨砂铝", (.44,.54,.61), .55, .32)
rack = material("货架结构", (.14,.225,.29), .48)
cargo = material("灰蓝周转箱", (.24,.35,.40))
edge = material("航线", (.038,.79,.69), .10)
apricot = material("障碍物", (.98,.32,.067), .33)
honey = material("橙色背光", (.95,.47,.12), .23)
floor = material("地面", (.043,.067,.088))
grid = material("地面网格", (.092,.15,.185))
base = material("展台", (.072,.116,.15), .25)
screen = material("冷光", (.63,.96,1.0))
lag = material("雷达扫描线", (.047,.56,.68), .10)

def collection(name):
    col = bpy.data.collections.new(name)
    s.collection.children.link(col)
    return col

def attach(obj, name, col, mat=None, parent=None):
    obj.name = name
    for old in list(obj.users_collection):
        old.objects.unlink(obj)
    col.objects.link(obj)
    if mat is not None: obj.data.materials.append(mat)
    if parent is not None: obj.parent = parent
    return obj

def pivot(name, col, parent=None):
    return attach(bpy.data.objects.new(name, None), name, col, parent=parent)

def bevel(obj, r):
    if r:
        m = obj.modifiers.new("圆角", "BEVEL")
        m.width, m.segments = r, 2
        n = obj.modifiers.new("角部法线", "WEIGHTED_NORMAL")
        n.keep_sharp = True
    return obj

def box(name, xyz, dims, mat, col, parent=None, r=0):
    bpy.ops.mesh.primitive_cube_add(size=1, location=xyz)
    o = bpy.context.object
    for v in o.data.vertices:
        for i in range(3):
            v.co[i] *= dims[i]
    return bevel(attach(o, name, col, mat, parent),r)

def cylinder(name, xyz, radius, height, mat, col, parent=None, lateral=False, r=0, vertices=32):
    bpy.ops.mesh.primitive_cylinder_add(vertices=vertices, radius=radius, depth=height,
                                      location=xyz, rotation=(pi/2 if lateral else 0,0,0))
    return bevel(attach(bpy.context.object,name,col,mat,parent),r)

def line(name, points, r, mat, col, parent=None, cyclic=False):
    d = bpy.data.curves.new(name,"CURVE")
    d.dimensions, d.resolution_u, d.bevel_depth, d.bevel_resolution = "3D", 1, r, 0
    u = d.splines.new("POLY")
    u.points.add(len(points)-1)
    for a,b in zip(u.points,points):
        a.co = (*b,1)
    u.use_cyclic_u = cyclic
    return attach(bpy.data.objects.new(name,d),name,col,mat,parent)

def circle(name, x, y, z, size, r, mat, col, par=None):
    return line(name, [(x+size*cos(i*pi/24),y+size*sin(i*pi/24),z) for i in range(48)], r, mat, col, par, True)

def join_meshes(col):
    groups={}
    for o in list(col.objects):
        if o.type == "MESH":
            groups.setdefault(o.parent,[]).append(o)
    bpy.context.view_layer.update()
    for par, group in groups.items():
        if len(group)<2: continue
        bpy.ops.object.select_all(action="DESELECT")
        for o in group: o.select_set(True)
        bpy.context.view_layer.objects.active=group[0]
        bpy.ops.object.convert(target="MESH")
        bpy.ops.object.join()
        bpy.context.object.name=col.name + (" "+par.name if par else " 地面与货架")

def car(col,name,scale=1,explode=False):
    p = pivot(name,col)
    p.scale = (scale,)*3
    deck = pivot("雷达与上盖",col,p) if explode else p
    wheels = [pivot("左轮",col,p),pivot("右轮",col,p)] if explode else [p,p]
    box("差速底盘",(0,0,.136),(.36,.276,.052),steel,col,p,.011)
    box("内部控制器",(-.028,0,.173),(.18,.142,.038),graphite,col,p,.006)
    for j in range(6):
        box("接头排针",(-.083+j*.021,-.079,.189),(.008,.013,.006),honey,col,p,.001)
    box("顶盖",(-.006,0,.208),(.334,.258,.023),graphite,col,deck,.011)
    box("冷光装饰条",(.150,0,.211),(.020,.182,.015),blue,col,deck,.004)
    cylinder("激光底座",(-.025,0,.232),.053,.019,steel,col,deck,r=.002)
    cylinder("激光窗",(-.025,0,.249),.049,.022,blue,col,deck,r=.002)
    cylinder("激光顶盖",(-.025,0,.265),.053,.014,graphite,col,deck,r=.003)
    for sign,wheel in zip((-1,1),wheels):
        yy=sign*.157
        cylinder("钝齿橡胶轮",(0,yy,.074),.074,.033,tire,col,wheel,True,.005,48)
        cylinder("外轮毂",(0,yy+sign*.018,.074),.044,.006,steel,col,wheel,True,.002)
        cylinder("轮毂中心",(0,yy+sign*.022,.074),.018,.006,blue,col,wheel,True,.002)
        for i in range(5):
            angle=i*2*pi/5
            cylinder("轮毂铆孔",(.031*cos(angle),yy+sign*.023,.074+.031*sin(angle)),.0032,.004,graphite,col,wheel,True,vertices=10)
    return p,deck,wheels

def sample(rows,t):
    ix=max(0,min(len(rows)-2,bisect.bisect_right(rows,t,key=lambda x:x["t"])-1))
    a,b=rows[ix:ix+2]
    w=max(0,min(1,(t-a["t"])/(b["t"]-a["t"])))
    values=[a[k]+w*(b[k]-a[k]) for k in ("x","y","obstacle_x","obstacle_y")]
    ang=b["yaw"]-a["yaw"]
    return *values,a["yaw"]+w*atan2(sin(ang),cos(ang))

def data(folder):
    with (folder/"轨迹.csv").open(encoding="utf-8", newline="") as f:
        rows=list(csv.DictReader(f))
    for r in rows:
        for k in ("t","x","y","yaw","obstacle_x","obstacle_y","v"):
            r[k]=float(r[k])
    return rows,json.loads((folder/"指标.json").read_text())

def trail(col,name,rows,xo,mat):
    pts=[(r["x"]+xo,r["y"],.032) for i,r in enumerate(rows) if i==0 or (r["x"],r["y"])!=(rows[i-1]["x"],rows[i-1]["y"])]
    o=line(name,pts,.023,mat,col)
    o.data.bevel_factor_mapping_end="SPLINE"
    return o

def world(name,filename,xo,ref,does_block=False):
    col=collection(name)
    sc=json.loads((maps/filename).read_text())
    rows,metric=data(ref)
    rows_block,metric_block=data(result/"转运区/ROS双节点/持续占道") if does_block else ([],{})
    x0,y0,x1,y1=sc["bounds"]
    mx,my=(x0+x1)/2+xo,(y0+y1)/2
    box("浮置台座",(mx,my,-.17),(x1-x0+.30,y1-y0+.30,.30),base,col,r=.11)
    box("平面投影",(mx,my,-.028),(x1-x0,y1-y0,.053),floor,col,r=.022)
    for j in range(int(y1)+1):box("横刻线",(mx,j,.007),(x1,.014,.010),grid,col)
    for i in range(int(x1)+1):box("纵刻线",(xo+i,my,.006),(.014,y1,.010),grid,col)
    for l,b,r,t in sc["shelves"]:
        for i in (l+.055,r-.055):
            for j in (b+.055,t-.055):
                box("角钢立柱",(xo+i,j,.44),(.082,.082,.88),rack,col,r=.014)
        for z in (.078,.49,.82):
            box("货架横梁",(xo+(l+r)/2,(b+t)/2,z),(r-l,t-b,.053),rack,col,r=.027)
        along=(r-l)>(t-b); count=min(6,max(2,int(round(max(r-l,t-b)/.78))))
        for i in range(count):
            x,y=(l+(i+.5)*(r-l)/count,(b+t)/2) if along else ((l+r)/2,b+(i+.5)*(t-b)/count)
            dx,dy=((r-l)*.81/count,(t-b)*.79) if along else ((r-l)*.79,(t-b)*.81/count)
            for z,mat in ((.267,cargo),(.657,base)):
                box("箱体",(xo+x,y,z),(dx,dy,.30),mat,col,r=.042)
                box("箱盖",(xo+x,y,z+.139),(dx*.99,dy*.99,.033),steel,col,r=.008)
    rings=[]
    for i,(x,y) in enumerate(sc["waypoints"]):
        circle("检查点轮廓 "+str(i+1),x+xo,y,.025,.335,.018,blue,col)
        rings.append(circle("到站点亮 "+str(i+1),x+xo,y,.035,.280,.044,screen,col))
        for k in range(i+1):
            box("检查点短刻", (x+xo+(k-i/2)*.086,y-.04,.022),(.032,.124,.012),blue,col,r=.004)
    robot=car(col,"巡检车",1.0)[0]
    ob=pivot("圆形动态障碍",col)
    radius=sc["moving_radius"]
    cylinder("圆形障碍物",(0,0,.26),radius,.52,apricot,col,ob,r=.035,vertices=48)
    cylinder("高亮顶面",(0,0,.52),radius*.94,.024,graphite,col,ob,r=.007,vertices=48)
    circle("障碍物外环",0,0,.532,radius*.8,.013,honey,col,ob)
    for a in (-.14,0,.14): box("障碍顶纹",(a,0,.538),(.046,.19,.008),honey,col,ob,r=.005)
    join_meshes(col)
    normal=trail(col,"真实横穿路线",rows,xo,edge)
    blocked=trail(col,"长期占道记录",rows_block,xo,honey) if rows_block else None
    return sc,rows,metric,rows_block,metric_block,robot,ob,rings,normal,blocked

w=world("仓库区","scene.json",0,result/"ROS运行/横穿")
z=world("转运区","transfer.json",15,result/"转运区/ROS双节点/巡检",True)

tech=collection("底盘与雷达结构示意")
hero, lid, wheels=car(tech,"巡检车结构",4.0,True)
hero.location=(45,1.0,.14)
deck=box("展台",(45,1,-.075),(3.15,2.20,.20),base,tech,r=.10)
circle("展示台环线",45,1,.038,1.14,.014,blue,tech)
for i in range(24):
    a=i*2*pi/24
    line("展台刻线",[(45+1.27*cos(a),1+1.27*sin(a),.032),(45+1.34*cos(a),1+1.34*sin(a),.032)],.008,grid,tech)
join_meshes(tech)

scans=collection("从位姿重算的车前激光")
rays=[(j,line("激光 "+str(j),[(0,0,0),(1,0,0)],.008,lag,scans))
      for j in range(46,76,3)]

camera=attach(bpy.data.objects.new("镜头",bpy.data.cameras.new("镜头")), "镜头",collection("摄影机"))
s.camera=camera
camera.data.clip_start,camera.data.clip_end=.03,100
def key(ob,field,frame,value):
    setattr(ob,field,value)
    ob.keyframe_insert(data_path=field,frame=frame)

def position(model, xo, t, frame, stopped=False):
    _,rows,metrics,rows_block,metric_block,bot,ob,rings,normal,blocked=model
    rows=rows_block if stopped else rows
    metrics=metric_block if stopped else metrics
    x,y,ox,oy,yaw=sample(rows,t)
    key(bot,"location",frame,(x+xo,y,0))
    key(bot,"rotation_euler",frame,(0,0,yaw))
    key(ob,"location",frame,(ox+xo,oy,0))
    for r,event in zip(rings,model[2]["inspections"]):
        key(r,"hide_render",frame,stopped or t<event["time_s"])
    if blocked is not None:
        key(normal,"hide_render",frame,stopped)
        key(blocked,"hide_render",frame,not stopped)
        key(blocked.data,"bevel_factor_end",frame,max(1e-4,min(1,t/1.2)))
    normal.data.bevel_factor_mapping_end="SPLINE"
    # 逐帧按已走的距离显示，而不是把已记录路线预先画出来。
    grid=[0]
    for a,b in zip(rows,rows[1:]):
        grid.append(grid[-1]+math.dist((a["x"],a["y"]),(b["x"],b["y"])))
    i=max(1,min(len(rows)-1,bisect.bisect_right(rows,t,key=lambda q:q["t"])))
    a,b=rows[i-1],rows[i]
    frac=max(0,min(1,(t-a["t"])/(b["t"]-a["t"])))
    key(normal.data,"bevel_factor_end",frame,max(1e-4,(grid[i-1]+frac*(grid[i]-grid[i-1]))/grid[-1]))
    return x,y,ox,oy,yaw

def mix(a,b,u): return a+(b-a)*u
marks=(0,4.5,8.5,15.5,20.5,25)
for f in range(1,601):
    t=(f-1)/24
    shot=bisect.bisect_right(marks,t)-1
    u=(t-marks[shot])/(marks[shot+1]-marks[shot])
    sm=u*u*(3-2*u)
    if shot==0:
        ta=52.7*min(1,.15+u);tz=58.3*min(1,.15+u)
        xyz=(mix(10.5,12.2,sm),mix(-6.6,-5.5,sm),mix(25.8,25.0,sm))
        aim=(12.35,4.85,.1); lens=32
    elif shot==1:
        ta,tz=0,0
        ang=mix(-1.13,-.58,sm)
        xyz=(45+5.40*cos(ang),1+5.40*sin(ang),mix(2.42,2.75,sm))
        aim=(45,1,.90);lens=34
        stretch=sin(pi*u)**.75
        key(lid,"location",f,(0,0,.185*stretch))
        for j,a in enumerate(wheels):key(a,"location",f,(0,(j*2-1)*.125*stretch,0))
    elif shot==2:
        ta=0;tz=mix(.55,9.2,u)
        xyz=(mix(13.0,13.6,sm),mix(.78,.25,sm),mix(2.1,2.5,sm))
        aim=(16.20,2.00,.14);lens=41
    elif shot==3:
        ta=0;tz=mix(9.2,58.3,min(1,1.12*u))
        xyz=(mix(21.7,20.8,sm),mix(1.1,3.75,sm),mix(15.2,16.4,sm))
        aim=(20.0,4.7,.12);lens=36
    else:
        ta=0;tz=mix(0,13.2,min(1,1.21*u))
        xyz=(mix(13.50,13.68,sm),mix(.56,.2,sm),mix(2.8,3.0,sm))
        aim=(16.35,1.95,.16);lens=43
    position(w,0,ta,f)
    x,y,ox,oy,yaw=position(z,15,tz,f,shot==4)
    vals=scan((x,y,yaw),(ox,oy),z[0]) if shot==2 else []
    for j,ray in rays:
        key(ray,"hide_render",f,shot!=2)
        if shot==2:
            a=yaw+RANGES[j]
            key(ray,"location",f,(x+15,y,.25))
            key(ray,"rotation_euler",f,(0,0,a))
            key(ray,"scale",f,(max(.001,min(2.7,vals[j])),1,1))
    key(camera,"location",f,xyz)
    key(camera,"rotation_euler",f,(Vector(aim)-Vector(xyz)).to_track_quat("-Z","Y").to_euler())
    key(camera.data,"lens",f,lens)
for f,label in ((1,"仓库区与转运区"),(109,"差速底盘与车载雷达"),(205,"等待横穿"),(373,"转运区四点巡检"),(493,"持续占道")):
    s.timeline_markers.new(label,frame=f)
s.frame_set(1)
args.save.parent.mkdir(parents=True,exist_ok=True)
bpy.ops.wm.save_as_mainfile(filepath=str(args.save.resolve()),compress=True)
