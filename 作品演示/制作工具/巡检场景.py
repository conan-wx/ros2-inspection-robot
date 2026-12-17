"""Blender 4.3+: 从已记录的位姿制作分镜。所有场景元素均由基本几何生成。"""
import bpy, argparse, sys, csv, json, math, bisect
from mathutils import Vector
from pathlib import Path
from math import sin,cos,pi
P=argparse.ArgumentParser();P.add_argument('--frames',type=Path);P.add_argument('--save',type=Path);P.add_argument('--start',type=int,default=1);P.add_argument('--end',type=int,default=480);P.add_argument('--sample',type=int)
args=P.parse_args(sys.argv[sys.argv.index('--')+1:] if '--' in sys.argv else [])
D=Path(__file__).resolve().parents[2]; sys.path.insert(0,str(D/'程序源码/inspection_patrol'))
from inspection_patrol.core import scan,RANGES
sc=json.loads((D/'程序源码/inspection_patrol/inspection_patrol/scene.json').read_text())
trace=list(csv.DictReader((D/'试验结果/巡检/轨迹.csv').open()))
for row in trace:
    for key in ('t','x','y','yaw','v','w','obstacle_x','obstacle_y'):row[key]=float(row[key])
ts=[r['t'] for r in trace]
bpy.ops.wm.read_factory_settings(use_empty=True)
s=bpy.context.scene;s.render.engine='BLENDER_WORKBENCH';s.render.resolution_x=2560;s.render.resolution_y=1440;s.render.resolution_percentage=100;s.render.fps=20
s.display.render_aa='FXAA'
world=bpy.data.worlds.new('夜间仓');s.world=world;world.color=(.022,.033,.047)
sh=s.display.shading;sh.light='STUDIO';sh.studio_light='paint.sl';sh.studiolight_rotate_z=.54
sh.color_type='MATERIAL';sh.background_type='WORLD';sh.show_shadows=True;sh.shadow_intensity=.26;sh.show_cavity=True;sh.cavity_type='SCREEN';sh.curvature_ridge_factor=.9;sh.curvature_valley_factor=.55;sh.show_specular_highlight=True
s.view_settings.view_transform='Standard';s.view_settings.look='None';s.render.image_settings.file_format='JPEG';s.render.image_settings.quality=91
def mat(n,rgb,metal=0,rough=.55):
    m=bpy.data.materials.new(n);m.diffuse_color=(*rgb,1);m.metallic=metal;m.roughness=rough;return m
char=mat('黑色阳极铝',(.077,.092,.112),.5,.28); black=mat('轮胎',(.029,.038,.047),.1,.7)
al=mat('铝板',(.37,.46,.49),.6,.32); shell=mat('云灰面板',(.58,.69,.68),.35,.37)
accent=mat('孔雀绿',(.003,.58,.47),.24,.32); white=mat('灯条',(.66,1,.84),.2,.3)
amber=mat('琥珀标识',(.91,.28,.056),.28,.3);yellow=mat('边缘黄',(.89,.49,.11),.1,.42)
floor=mat('水磨石',(.054,.081,.092),.05,.82);grid=mat('刻度线',(.114,.177,.18),.05,.7)
rack=mat('货架钢',(.14,.22,.25),.48,.4);parcel=mat('周转箱',(.19,.27,.29),.12,.75);rail=mat('护挡',(.26,.32,.31),.45,.45)
def coll(n):
    c=bpy.data.collections.new(n);s.collection.children.link(c);return c
C=coll('巡检车');W=coll('仓库与检查点');G=coll('横穿障碍物');A=coll('轨迹与几何扫描');K=coll('摄影机')
def add(o,name,c,ma=None,parent=None):
    o.name=name
    for old in list(o.users_collection):old.objects.unlink(o)
    c.objects.link(o)
    if ma:o.data.materials.append(ma)
    if parent:o.parent=parent
    return o
def bevel(o,n):
    if n:
        b=o.modifiers.new('倒角','BEVEL');b.width=n;b.segments=2
        z=o.modifiers.new('法线','WEIGHTED_NORMAL');z.keep_sharp=True
    return o
def cube(n,loc,dims,ma,c=W,p=None,b=0):
    bpy.ops.mesh.primitive_cube_add(size=1,location=loc);o=bpy.context.object
    for v in o.data.vertices: v.co.x*=dims[0];v.co.y*=dims[1];v.co.z*=dims[2]
    return bevel(add(o,n,c,ma,p),b)
def cyl(n,loc,r,depth,ma,c=C,p=None,rot=(0,0,0),N=40,b=0):
    bpy.ops.mesh.primitive_cylinder_add(vertices=N,radius=r,depth=depth,location=loc,rotation=rot);o=bpy.context.object;return bevel(add(o,n,c,ma,p),b)
def empty(n,c):
    o=bpy.data.objects.new(n,None);c.objects.link(o);return o
def path(n,pts,r,ma,c=W,p=None,cyclic=False):
    d=bpy.data.curves.new(n,'CURVE');d.dimensions='3D';d.resolution_u=1;d.bevel_depth=r;d.bevel_resolution=1
    l=d.splines.new('POLY');l.points.add(len(pts)-1)
    for v,q in zip(l.points,pts):v.co=(*q,1)
    l.use_cyclic_u=cyclic;o=bpy.data.objects.new(n,d);return add(o,n,c,ma,p)
def ring(n,x,y,z,r,th,ma,c=W,p=None):
    return path(n,[(x+r*cos(i*2*pi/48),y+r*sin(i*2*pi/48),z) for i in range(48)],th,ma,c,p,True)
body=empty('差速底盘位姿',C)
# 340×240 mm 底板；轮距 300 mm，轮半径 65 mm。外观示意，不是加工图。
cube('底板',(0,0,.096),(.340,.240,.004),al,C,body,.0018)
cube('电控盒',(-.026,0,.12),(.218,.150,.038),char,C,body,.008)
for sign in (-1,1):
    y=sign*.15
    cyl('无刷轮胎',(0,y,.065),.065,.018,black,C,body,(pi/2,0,0),64,.0019)
    cyl('外轮毂',(0,y+sign*.0096,.065),.044,.002,al,C,body,(pi/2,0,0),48,.0008)
    cyl('轴盖',(0,y+sign*.011,.065),.017,.004,accent,C,body,(pi/2,0,0),32,.0008)
    for i in range(8):
        xx=.032*cos(i*pi/4);zz=.065+.032*sin(i*pi/4)
        cyl('轮毂螺钉',(xx,y+sign*.011,.065+(zz-.065)),.0026,.002,char,C,body,(pi/2,0,0),12)
    for x in (-.146,.146):
        cyl('立柱',(x,sign*.096,.126),.005,.054,al,C,body,N=12)
        cyl('螺栓',(x,sign*.096,.155),.006,.004,char,C,body,N=8)
cube('上盖',(0,0,.151),(.328,.228,.005),shell,C,body,.002)
cube('盖板导线槽',(0,-.070,.156),(.22,.017,.004),accent,C,body,.001)
cube('前防撞条',(.169,0,.100),(.012,.207,.021),black,C,body,.004)
for y in (-.077,.077):cube('前灯',(.176,y,.105),(.002,.030,.005),white,C,body,.0007)
for i in range(10):cube('散热孔',(-.061+i*.012,.071,.155),(.004,.027,.002),char,C,body,.001)
for x in (-.10,.105):
    for y in (-.04,.04):cyl('紧固件',(x,y,.156),.0035,.002,char,C,body,N=8)
cube('雷达托盘',(0,0,.161),(.118,.118,.003),char,C,body,.001)
cyl('雷达底座',(0,0,.172),.039,.019,black,C,body,N=48,b=.0015)
cyl('扫描窗',(0,0,.190),.037,.018,accent,C,body,N=48,b=.001)
cyl('雷达壳',(0,0,.204),.039,.011,char,C,body,N=48,b=.002)
ring('雷达环线',0,0,.209,.030,.0015,al,C,body)
# 场景以地图尺寸布置；货架每个货位按对象合并，控制工作台渲染开销。
cube('地面',(6,4,-.045),(12.1,8.10,.08),floor,b=.02)
for i in range(13):cube('地面纵线',(i,4,-.002),(.010,8,.003),grid)
for i in range(9):cube('地面横线',(6,i,-.001),(12,.010,.003),grid)
for x,y,dx,dy in [(6,0,12,.04),(6,8,12,.04),(0,4,.04,8),(12,4,.04,8)]:
    cube('地图边线',(x,y,.004),(dx,dy,.009),rail,b=.002)
for idx,(xa,ya,xb,yb) in enumerate(sc['shelves']):
    xx=(xa+xb)/2;yy=(ya+yb)/2;w=xb-xa;h=yb-ya
    for sx in (xa+.042,xb-.042):
        for sy in (ya+.045,yb-.045):cube('立柱',(sx,sy,.71),(.067,.067,1.42),rack,b=.013)
    for z in (.12,.70,1.30):cube('货架横梁',(xx,yy,z),(w,h,.060),rack,b=.015)
    for z in (.36,.94):
        for ii in range(3):
            for jj in range(2):
                l=w*.272;d=h*.408;px=xa+w*(ii+.5)/3;py=ya+h*(jj+.5)/2
                cube('周转箱',(px,py,z),(l,d,.37),parcel,b=.025)
                cube('箱体棱边',(px,py,z+.185),(l*1.035,d*1.035,.023),rail,b=.008)
for i,(xx,yy) in enumerate(sc['waypoints'],1):
    ring('检查点环',xx,yy,.009,.28,.014,accent)
    for k in range(4):
        a=k*pi/2
        path('站点短划',[(xx+.32*cos(a),yy+.32*sin(a),.009),(xx+.43*cos(a),yy+.43*sin(a),.009)],.012,shell)
# 橙色圆柱代表模拟的移动圆盘，不给它拟人或指定设备型号。
ob=empty('移动障碍物位置',G);cyl('圆形移动障碍',(0,0,.16),sc['moving_radius'],.32,amber,G,ob,N=64,b=.028)
cyl('障碍压顶',(0,0,.325),.269,.028,char,G,ob,N=64,b=.008);ring('障碍轮廓',0,0,.344,.246,.008,yellow,G,ob)
for i in range(4):
    a=pi*.25+i*pi*.5; xx=.15*cos(a);yy=.15*sin(a);cube('顶面短划',(xx,yy,.342),(.026,.070,.012),yellow,G,ob,b=.004)
# 车前 75° 两侧，抽取仿真扫描的 11 束，保留床头无遮挡时的真实射程；其余不画。
rays=[]
for j in range(35,86,5):
    ray=path('扫描线'+str(j),[(0,0,0),(1,0,0)],.0020,accent,A)
    hit=cyl('回波'+str(j),(0,0,0),.013,.012,white,A,N=12)
    rays.append((j,ray,hit))
# 仅画走过的轨迹：累计实长 / 全长映射到折线截取比例。
pts=[];distances=[]
for r in trace:
    p=(r['x'],r['y'],.016);d=math.dist(p,pts[-1]) if pts else 0
    if d>1e-6 or not pts:pts.append(p)
    distances.append((distances[-1] if distances else 0)+d)
trail=path('已行路线',pts,.022,accent,A);trail.data.bevel_factor_mapping_end='SPLINE'
camera=bpy.data.objects.new('主摄影机',bpy.data.cameras.new('主摄影机'));K.objects.link(camera);s.camera=camera;camera.data.clip_start=.015;camera.data.clip_end=150;camera.data.type='PERSP'
# 堆叠渲染为一件对象以减少逐帧提交开销，各部分仍可进入编辑模式按材质分离。
for collection in (C,W,G):
    roots={}
    for o in list(collection.objects):
        if o.type=='MESH':roots.setdefault(o.parent,[]).append(o)
    for par,objects in roots.items():
        bpy.ops.object.select_all(action='DESELECT')
        for o in objects:o.select_set(True)
        bpy.context.view_layer.objects.active=objects[0]
        # 在合并前烘焙倒角。
        bpy.ops.object.convert(target='MESH');bpy.ops.object.join()
        bpy.context.view_layer.objects.active.name=collection.name+'网格'
bpy.ops.object.select_all(action='DESELECT')
def seg_at(f):
    t=(f-1)/20.
    if t<4.2:return 0,t/4.2,t*.21
    if t<9.3:return 1,(t-4.2)/5.1,.55+(t-4.2)*1.1
    if t<15.2:return 2,(t-9.3)/5.9,6+(t-9.3)*1.42
    return 3,(t-15.2)/8.8,14.3+(t-15.2)*(52.7-14.3)/8.75
def pos(t):
    t=min(ts[-1],max(ts[0],t));i=max(0,bisect.bisect_right(ts,t)-1);j=min(len(ts)-1,i+1);u=(t-ts[i])/max(1e-6,ts[j]-ts[i])
    def val(k):return trace[i][k]+u*(trace[j][k]-trace[i][k])
    d=trace[j]['yaw']-trace[i]['yaw'];a=trace[i]['yaw']+u*math.atan2(sin(d),cos(d))
    return val('x'),val('y'),a,val('obstacle_x'),val('obstacle_y'),(distances[i]+u*(distances[j]-distances[i]))/distances[-1]
def bake(f):
    seg,u,t=seg_at(f);x,y,a,ox,oy,fac=pos(t)
    body.location=(x,y,0);body.rotation_euler=(0,0,a);ob.location=(ox,oy,0)
    if seg==0:
        v=1.03+u*.10; ang=math.radians(-54+u*35);cam=(x+v*cos(ang),y+v*sin(ang),.32+.22*u);target=(x-.014,y,.103);lens=61+6*u
    elif seg==1:
        target=(1.84+.19*u,1.09+.13*u,.12);cam=(target[0]+.13+.30*u,target[1]-2.45+.12*u,2.13+.24*u);lens=47
    elif seg==2:
        target=(x+.11,y+.035,.10);cam=(x-.90-.18*u,y-1.06-.1*u,.82+.28*u);lens=42+6*u
    else:
        target=(5.95,3.92,.0);cam=(5.95+2.0*(1-u),3.92-3.0*(1-u)-1.2,12.8+.5*u);lens=31
    camera.location=cam;rot=(Vector(target)-Vector(cam)).to_track_quat('-Z','Y').to_euler();camera.rotation_euler=rot;camera.data.lens=lens
    camera.keyframe_insert(data_path='location',frame=f);camera.keyframe_insert(data_path='rotation_euler',frame=f);camera.data.keyframe_insert(data_path='lens',frame=f)
    for obj,field in [(body,'location'),(body,'rotation_euler'),(ob,'location')]:obj.keyframe_insert(data_path=field,frame=f)
    trail.data.bevel_factor_end=max(.000001,fac);trail.data.keyframe_insert(data_path='bevel_factor_end',frame=f)
    if seg==1 or seg==2:
        vv=scan((x,y,a),(ox,oy),sc)
        for j,ray,bpt in rays:
            alpha=a+RANGES[j];le=vv[j];ray.location=(x,y,.19);ray.rotation_euler.z=alpha;ray.scale=(max(1e-5,le),1,1);bpt.location=(x+le*cos(alpha),y+le*sin(alpha),.19)
    for j,ray,bpt in rays:
        for o in (ray,bpt):
            o.hide_render=seg not in (1,2);o.keyframe_insert(data_path='hide_render',frame=f)
        if seg in (1,2):
            for o,field in [(ray,'location'),(ray,'rotation_euler'),(ray,'scale'),(bpt,'location')]:o.keyframe_insert(data_path=field,frame=f)
s.frame_start=1;s.frame_end=480
for i in range(1,481):bake(i)
for name,f in [('差速底盘',1),('移动障碍物横穿',85),('恢复行驶',187),('四点巡检',305)]:s.timeline_markers.new(name,frame=f)
s.frame_set(1)
if args.save:
    args.save.parent.mkdir(exist_ok=True,parents=True);bpy.ops.wm.save_as_mainfile(filepath=str(args.save.resolve()),compress=True)
if args.frames:
    args.frames.mkdir(exist_ok=True,parents=True)
    for f in ([args.sample] if args.sample else range(args.start,args.end+1)):
        p=args.frames/('%04d.jpg'%f)
        if not p.exists():
            s.frame_set(f);s.render.filepath=str(p.resolve());bpy.ops.render.render(write_still=True)
