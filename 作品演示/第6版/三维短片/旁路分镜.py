"""从第六版固定占道轨迹重建四段镜头。Blender 4.3。"""
import argparse,bpy,math,sys
from math import pi,sin,cos
from pathlib import Path
from mathutils import Vector
here=Path(__file__).resolve().parent
sys.path.insert(0,str(here.parent/"原生仿真"))
from 回放数据 import load,sample,completed
sys.path.insert(0,str(here))
from 镜头时间 import timeline,FRAME_COUNT,FPS
arg=argparse.ArgumentParser();arg.add_argument("--save",type=Path,required=True)
args=arg.parse_args(sys.argv[sys.argv.index("--")+1:])
bpy.ops.wm.read_factory_settings(use_empty=True)
s = bpy.context.scene
s.render.engine = "BLENDER_WORKBENCH"
s.render.resolution_x, s.render.resolution_y, s.render.resolution_percentage = 2560, 1440, 100
s.render.fps = FPS
s.frame_start, s.frame_end = 1, FRAME_COUNT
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

def points_curve(name,points,width,mat,col):
    if len(points)<2:return None
    return line(name,points,width,mat,col)
def setkey(o,field,f,value):
    setattr(o,field,value);o.keyframe_insert(data_path=field,frame=f)
mauve=material("临时路径 · 淡紫",(.68,.42,.97),.06)
copper=material("观察范围 · 铜",(.98,.40,.085),.25)
chalk=material("候车刻度",(.49,.57,.61),.10)
scenarios=[load(k) for k in ("转运区原策略","转运区绕行","窄口绕行")]
worlds=[]
for k,(sc,m,rows) in enumerate(scenarios):
    xo=22*k
    col=collection(("默认策略 / 转运区","开放绕行 / 转运区","开放绕行 / 窄口")[k])
    x0,y0,x1,y1=sc["bounds"]; mx,my=(x0+x1)/2+xo,(y0+y1)/2
    box("图板",(mx,my,-.16),(x1-x0+.24,y1-y0+.24,.30),base,col,r=.082)
    box("场地",(mx,my,-.033),(x1-x0,y1-y0,.059),floor,col,r=.025)
    for i in range(math.ceil(x0),math.floor(x1)+1):
        box("x 刻度",(xo+i,my,.003),(.012,y1-y0,.006),grid,col)
    for i in range(math.ceil(y0),math.floor(y1)+1):
        box("y 刻度",(mx,i,.003),(x1-x0,.012,.006),grid,col)
    for j,(a,b,c,d) in enumerate(sc["shelves"]):
        # 每个货架严格占用地图矩形，端部立柱不扩出其边界。
        if k<2:
            for x in (a+.04,c-.04):
                for y in (b+.04,d-.04):
                    box("立柱",(x+xo,y,.31),(.066,.066,.62),rack,col,r=.008)
            for h in (.08,.55):
                box("长梁",((a+c)/2+xo,(b+d)/2,h),(c-a,d-b,.058),rack,col,r=.023)
            cells=max(2,int((c-a)/.8))
            for j in range(cells):
                x=a+(j+.5)*(c-a)/cells+xo
                box("周转箱",(x,(b+d)/2,.32),((c-a)/cells*.89,d-b-.13,.34),cargo,col,r=.027)
                box("箱扣",(x,(b+d)/2,.49),(.20,d-b-.1,.024),steel,col,r=.009)
        else:
            box("窄口墙体",((a+c)/2+xo,(b+d)/2,.28),(c-a,d-b,.56),rack,col,r=.025)
            box("挡边",((a+c)/2+xo,(b+d)/2,.569),(c-a-.02,d-b-.02,.025),steel,col,r=.012)
    rings=[]
    for q,(x,y) in enumerate(sc["waypoints"]):
        circle("检查点边框",x+xo,y,.012,.24,.014,blue,col)
        for i in range(q+1):box("目标短划",(x+xo+(i-q/2)*.061,y,.017),(.024,.095,.014),blue,col)
        rings.append(circle("已到点",x+xo,y,.018,.26,.031,edge,col))
    bot=car(col,"实际位姿")[0]
    ob=rows[0]
    # 圆柱和光圈表示实验的固定圆形障碍，非货架外危险区。
    bx,by=ob["obstacle_x"]+xo,ob["obstacle_y"]
    cylinder("占道障碍",(bx,by,.215),sc["moving_radius"],.43,apricot,col,r=.027)
    cylinder("顶面",(bx,by,.436),sc["moving_radius"]*.90,.03,graphite,col,r=.008)
    for off in (-.10,0,.10):box("顶面标记",(bx+off,by,.454),(.049,.15,.011),honey,col,r=.003)
    tx=rows[0]["x"];ty=rows[0]["y"];way=sc["waypoints"][0]
    # 虚线指示首检查点方向，仅为场景标注，不称原 A* 指令。
    for n in range(0,13,2):
        f=n/13;g=(n+1)/13
        line("首检查点方位",[(xo+tx+(way[0]-tx)*f,ty+(way[1]-ty)*f,.013),(xo+tx+(way[0]-tx)*g,ty+(way[1]-ty)*g,.013)],.014,chalk,col)
    re=m.get("replans",[])
    bounds=[]; path=None
    if re:
        ev=re[0]; x,y,u,v=ev["observed_box_m"];x+=xo;u+=xo
        for px,dx in ((x,1),(u,-1)):
            for py,dy in ((y,1),(v,-1)):
                bounds.append(line("扫描形成的占据边界",[(px+dx*.14,py,.032),(px,py,.032),(px,py+dy*.14,.032)],.018,copper,col))
        if ev.get("path_m"):
            path=line("第 1 段重规划路线",[(xo+u,v,.028) for u,v in ev["path_m"]],.021,mauve,col)
    # 已行进距离按每帧实际位置增长，不用预绘的全程轨迹冒充运动。
    pts=[];dist=[0.]
    for i,r in enumerate(rows):
        xy=(r['x']+xo,r['y'],.05)
        if not pts or xy!=pts[-1]: pts.append(xy)
        if i:dist.append(dist[-1]+math.hypot(r["x"]-rows[i-1]["x"],r["y"]-rows[i-1]["y"]))
    route=points_curve("已行进轨迹",pts,.029,edge if k==1 else honey,col)
    if route:route.data.bevel_factor_mapping_end="SPLINE"
    join_meshes(col)
    worlds.append((bot,bounds,path,rings,route,dist))
cam=attach(bpy.data.objects.new("摄影机",bpy.data.cameras.new("摄影机")),"摄影机",collection("镜头"))
s.camera=cam;cam.data.type="ORTHO";cam.data.clip_start=.02;cam.data.clip_end=120
for f in range(1,FRAME_COUNT+1):
    shot,u,ix,t=timeline(f,scenarios)
    sc,m,rows=scenarios[ix]; xo=ix*22;idx,r=sample(scenarios[ix],t)
    bot,bounds,path,rings,route,dist=worlds[ix]
    setkey(bot,"location",f,(xo+r["x"],r["y"],0));setkey(bot,"rotation_euler",f,(0,0,r["yaw"]))
    completed_count=completed(m,t)
    for i,x in enumerate(rings):setkey(x,"hide_render",f,completed_count<i+1)
    for x in bounds:setkey(x,"hide_render",f,t+1e-7<m["replans"][0]["time_s"])
    if path:setkey(path,"hide_render",f,t+1e-7<m["replans"][0]["time_s"] or completed_count>=1)
    if route and dist[-1]:
        d=dist[idx]+math.hypot(r["x"]-rows[idx]["x"],r["y"]-rows[idx]["y"])
        setkey(route.data,"bevel_factor_end",f,min(1,max(0,d/dist[-1])))
    if shot==0:
        target=Vector((xo+1.20,2.08+.13*u,.15)); eye=target+Vector((3.1+.4*u,-3.2,2.5+.5*u)); scale=3.38+.15*u
    elif shot==1:
        q=max(0,(u-.38)/.62);q=q*q*(3-2*q)
        target=Vector((xo+1.26+1.8*q,2.38+.25*q,.06));eye=target+Vector((.65+.25*u,-3,9));scale=2.85+6.3*q
    elif shot==2:
        target=Vector((xo+4.7+.21*u,4.37,.04));eye=target+Vector((2.8-1.3*u,-5.4,11.5));scale=17.7-.55*u
    else:
        target=Vector((xo+1.18+.28*u,2.45,.09));eye=target+Vector((2.5,-3.8,4.3));scale=3.55+.42*u
    setkey(cam,"location",f,eye)
    setkey(cam,"rotation_euler",f,(target-eye).to_track_quat('-Z','Y').to_euler())
    setkey(cam.data,"ortho_scale",f,scale)
for action in bpy.data.actions:
    for curve in action.fcurves:
        for kp in curve.keyframe_points:kp.interpolation="LINEAR"
for f,n in [(1,"原策略停车"),(61,"重规划"),(121,"绕行四点"),(234,"窄口没有通路")]:s.timeline_markers.new(n,frame=f)
s.render.threads_mode="FIXED";s.render.threads=2;s.frame_set(1)
bpy.context.preferences.filepaths.save_version=0
bpy.ops.wm.save_as_mainfile(filepath=str(args.save.resolve()),compress=True)
