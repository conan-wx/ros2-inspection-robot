"""用原始位姿给三维车体和摄影机逐帧打键；不运行物理或另造路线。"""
import bpy,math,sys,argparse
from math import pi,sin,cos
from pathlib import Path
from mathutils import Vector
here=Path(__file__).resolve().parent
sys.path[:0]=[str(here),str(here.parent/'原生仿真')]
from 轨迹读数 import load,sample,obstacles,events
from 跟拍时间 import FPS,COUNT,frame_at
a=argparse.ArgumentParser();a.add_argument('--save',type=Path,required=True);args=a.parse_args(sys.argv[sys.argv.index('--')+1:])
bpy.ops.wm.read_factory_settings(use_empty=True); s=bpy.context.scene;s.render.engine='BLENDER_WORKBENCH'
s.render.resolution_x,s.render.resolution_y,s.render.resolution_percentage=2560,1440,100
s.render.fps=FPS;s.frame_start,s.frame_end=1,COUNT;s.render.image_settings.file_format='JPEG';s.render.image_settings.quality=94
s.display.render_aa='FXAA';s.view_settings.view_transform='Standard';s.view_settings.look='None';s.world=bpy.data.worlds.new('冷灰影棚');s.world.color=(.025,.035,.043)
shade=s.display.shading;shade.light,shade.studio_light='STUDIO','paint.sl';shade.studiolight_rotate_z=.5;shade.color_type,shade.background_type='MATERIAL','WORLD'
shade.show_shadows=False;shade.show_cavity=False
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
def key(o,k,f,v):
    setattr(o,k,v);o.keyframe_insert(data_path=k,frame=f)
def inlay(n,mat): return material(n,mat)
plinth=inlay("基座 · 潮湿沥青",(.034,.057,.065)); deck=inlay("地坪 · 石墨灰",(.125,.163,.166))
strip=inlay("刻线 · 灰绿",(.23,.29,.29));enamel=inlay("货架 · 浅灰烤漆",(.53,.58,.54))
ink=inlay("端挡 · 石墨蓝",(.077,.106,.12)); signal=inlay("占道物 · 朱红",(.97,.159,.045))
pathcolors=[inlay("首条旁路 · 琥珀",(.98,.52,.051)),inlay("第二条旁路 · 水绿",(.064,.98,.70))]
pale=inlay("已走 · 雪白",(.91,.96,.92))
def environment(k,offset):
    sc,m,rs,_=load(k);col=collection('岔口' if k=='two' else '窄口');x0,y0,x1,y1=sc['bounds'];w,h=x1-x0,y1-y0;mx=offset+(x0+x1)/2;my=(y0+y1)/2
    box("铣边底台",(mx,my,-.18),(w+.25,h+.25,.3),plinth,col,r=.07);box("标线地坪",(mx,my,-.031),(w,h,.055),deck,col)
    for x in range(math.ceil(x0),math.floor(x1)+1):box('米格', (offset+x,my,-.002),(.011,h,.006),strip,col)
    for y in range(math.ceil(y0),math.floor(y1)+1):box('米格', (mx,y,-.002),(w,.011,.006),strip,col)
    for a,b,c,d in sc['shelves']:
        # 矩形沿地图边界布置。矮台代替实物货架，保持镜头视线敞开。
        w,h=c-a,d-b;cx=offset+(c+a)/2;cy=(d+b)/2
        box('灰色隔台',(cx,cy,.103),(w,h,.206),ink,col,r=.018)
        box('浅色顶盖',(cx,cy,.219),(w-.015,h-.015,.035),enamel,col,r=.012)
        horizontal=w>h;length=max(w,h);short=min(w,h)
        for j in range(int(length/.43)):
            u=-length/2+.24+j*.43
            box('板缝',(cx+(u if horizontal else 0),cy+(0 if horizontal else u),.24),((.013 if horizontal else short*.9),(short*.9 if horizontal else .013),.008),ink,col)
    for i,(x,y) in enumerate(sc['waypoints'],1):
        circle('检查点',offset+x,y,.013,.222,.016,blue,col)
        for j in range(i):box('检查点编号',(offset+x+(j-(i-1)/2)*.048,y,.013),(.017,.084,.012),blue,col)
    for i,(x,y) in enumerate(obstacles(rs[0]),1):
        x+=offset;rad=sc['moving_radius']; cylinder('第%d占道物'%i,(x,y,.146),rad,.29,signal,col,r=.014)
        cylinder('顶圈',(x,y,.294),rad*.89,.016,ink,col,r=.003)
        for j in range(i):
            box('顶面刻痕',(x+(j-(i-1)/2)*.083,y,.309),(.03,.145,.016),pale,col)
        circle('落地轮廓',x,y,.01,rad+.035,.010,signal,col)
    bot=car(col,'跟踪位姿 / '+k)[0]; join_meshes(col)
    paths=[];boxes=[]
    for ei,e in enumerate(m['replans']):
        color=pathcolors[min(1,ei)];boxparts=[];u,v,r,t=e['observed_box_m']
        for x,dx in [(u,1),(r,-1)]:
            for y,dy in [(v,1),(t,-1)]:
                boxparts.append(line('扫描包围框',[(offset+x+dx*.095,y,.028),(offset+x,y,.028),(offset+x,y+dy*.095,.028)],.012,color,col))
        boxes.append(boxparts)
        pts=[(offset+x,y,.034+ei*.004) for x,y in e.get('path_m',[])]
        paths.append(line('第%d条候选路线'%(ei+1),pts,.019,color,col) if len(pts)>1 else None)
    # 弧长用于控制沿轨迹生长的白色线。
    pts=[];lens=[0.]
    for i,r in enumerate(rs):
        xyz=(offset+r['x'],r['y'],.057)
        if not pts or xyz!=pts[-1]:pts.append(xyz)
        if i:lens.append(lens[-1]+math.hypot(r['x']-rs[i-1]['x'],r['y']-rs[i-1]['y']))
    trail=line('实际已走轨迹',pts,.016,pale,col) if len(pts)>1 else None
    if trail:trail.data.bevel_factor_mapping_end='SPLINE'
    return bot,boxes,paths,lens,trail
world={k:environment(k,off) for k,off in [('two',0),('gate',30)]}
cam=attach(bpy.data.objects.new('随车摄影机',bpy.data.cameras.new('随车摄影机')),'随车摄影机',collection('摄影'));s.camera=cam;cam.data.type='ORTHO';cam.data.clip_start=.02;cam.data.clip_end=90
for f in range(1,COUNT+1):
    k,t,chapter=frame_at(f);b=load(k);sc,m,rows,_=b;idx,r=sample(b,t);off=30 if k=='gate' else 0
    bot,boxes,paths,lens,trail=world[k];key(bot,'location',f,(off+r['x'],r['y'],.009));key(bot,'rotation_euler',f,(0,0,r['yaw']))
    es=events(m,t)
    for j,(bs,p) in enumerate(zip(boxes,paths)):
        for ob in bs:key(ob,'hide_render',f,j>=len(es))
        if p:key(p,'hide_render',f,j!=len(es)-1 or t>=next((u['time_s'] for u in m['inspections']),1e20))
    if trail and lens[-1]:key(trail.data,'bevel_factor_end',f,min(1,(lens[idx]+math.hypot(r['x']-rows[idx]['x'],r['y']-rows[idx]['y']))/lens[-1]))
    # 用对称低通平滑车位，摄影机看的略靠前；车体本身不做平滑。
    smooth=[sample(b,t+d)[1] for d in [-.4,-.2,.0,.2,.4,.6,.8]]
    sx=sum(r['x'] for r in smooth)/7;sy=sum(r['y'] for r in smooth)/7
    v=(f-1)/FPS
    if k=='gate':
        ob=obstacles(rows[0])[0];sx=.70*sx+.30*ob[0];sy=.70*sy+.30*ob[1];scale=3.90+.18*(v-14)
        sight=Vector((2.1,-3.8,3.8))
    else:
        phase=min(1,max(0,(v-8.5)/4.7));phase=phase*phase*(3-2*phase)
        scale=3.65+phase*3.35+.18*math.sin(v*.42)
        if chapter==1 and len(obstacles(rows[0]))>1:
            # 控制视野中心轻偏到将要遇见的障碍，不改变画面上的车位。
            u=min(1,max(0,(v-2.7)/3.6));u=.25*u*u*(3-2*u)*min(1,max(0,(8.5-v)/1.25));ox,oy=obstacles(rows[0])[1];sx=(1-u)*sx+u*ox;sy=(1-u)*sy+u*oy
        sight=Vector((2.1-.065*v,-3.4,3.25+.18*v))
    target=Vector((off+sx,sy,.095));eye=target+sight
    key(cam,'location',f,eye);key(cam,'rotation_euler',f,(target-eye).to_track_quat('-Z','Y').to_euler());key(cam.data,'ortho_scale',f,scale)
for action in bpy.data.actions:
    for curve in action.fcurves:
        for kp in curve.keyframe_points:kp.interpolation='LINEAR'
for f,n in [(1,'接近第一个阻点'),(42,'绕行'),(130,'驶出第二个岔口'),(211,'独立窄口试验')]:s.timeline_markers.new(n,frame=f)
s.render.threads_mode='FIXED';s.render.threads=2;s.frame_set(1);bpy.context.preferences.filepaths.save_version=0
bpy.ops.wm.save_as_mainfile(filepath=str(args.save.resolve()),compress=True)
