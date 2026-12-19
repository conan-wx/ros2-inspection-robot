"""从 ROS 双节点 CSV 生成镜头；保存自包含场景，也可另改轨迹重新生成。"""
from pathlib import Path
import sys,math,json
from math import sin,cos,pi
import bpy
from mathutils import Vector
HERE=Path(__file__).resolve().parent;sys.path[:0]=[str(HERE),str(HERE.parent)]
from 读轨迹 import *
bpy.ops.wm.read_factory_settings(use_empty=True)
from 车与行人 import *
s=bpy.context.scene;sc=json.loads(MAP.read_text())
s.render.engine='BLENDER_WORKBENCH';s.render.resolution_x,s.render.resolution_y,s.render.resolution_percentage=2560,1440,100
s.view_settings.view_transform='Standard';s.render.fps=16;s.frame_start=1;s.frame_end=288
s.render.image_settings.file_format='JPEG';s.render.image_settings.quality=94;s.display.render_aa='FXAA'
s.world=bpy.data.worlds.new('云灰摄影棚');s.world.color=(.07,.092,.10)
sh=s.display.shading;sh.light='STUDIO';sh.studio_light='paint.sl';sh.studiolight_rotate_z=.85
sh.color_type='MATERIAL';sh.background_type='WORLD';sh.show_shadows=True;sh.shadow_intensity=.30;sh.show_cavity=False
s.display.shading.show_specular_highlight=True
build_floor(sc);bot=robot(sc['robot_radius']);actor,feet=person(sc['moving_radius'])
# 轮边两条线只画 V8 停车后的判定窗口（长 0.71 m，半宽 0.275 m）。
gate=null('停车区｜随车');gate.parent=bot
for side in [-1,1]:
    box('测距窗口 / 两侧',(.71/2,side*.275,.009),(.71,.010,.006),teal,gate)
    box('窗口端点',(.71,side*.235,.009),(.012,.082,.006),teal,gate)
# 镜头目标偏向开放的图面右侧，左侧放编辑完成后的文字。
data=bpy.data.cameras.new('跟拍镜头');cam=bpy.data.objects.new('摄影机',data);s.collection.objects.link(cam);s.camera=cam
data.lens=60;data.sensor_width=36;data.clip_start=.02;data.clip_end=160
for frame in range(1,s.frame_end+1):
    sec=(frame-1)/s.render.fps;case,t,cut=frame_t(sec,True)
    x,y,yaw,px,py=pose(case,NEW,t);q,_=sample(case,NEW,t)
    bot.location=(x,y,0);bot.rotation_euler[2]=yaw;actor.location=(px,py,0)
    # 观察圆无朝向；人物始终朝行走轴，脚部只示意，停止则复位。
    proj=pose(case,NEW,max(0,t-.04));dx=px-proj[3];speed=min(1,abs(dx)/.04)
    for k,ft in enumerate(feet):
        ph=(1 if k==0 else -1)*sin(19*px);ft.location.x=.065*ph*speed;ft.location.z=.015*max(0,ph)*speed;ft.keyframe_insert(data_path='location',frame=frame)
    gate.scale=(1,1,1) if q['release_state'] in ('occupied','confirm','released','expired') else (0,0,0)
    gate.keyframe_insert(data_path='scale',frame=frame)
    bot.keyframe_insert(data_path='location',frame=frame);bot.keyframe_insert(data_path='rotation_euler',frame=frame);actor.keyframe_insert(data_path='location',frame=frame)
    # 四次调度：仓内侧逆光远景、扫描区近景、两人从画面中心错开、单独的固定占道。
    mid=Vector(((x+px)/2,(y+py)/2,0))
    if cut==0:
        u=sec/4.8;ang=-.68+.48*u;dist=5.2-.75*u;zoom=55
        off=Vector((dist*cos(ang),dist*sin(ang),1.60+.25*u));z=.45
    elif cut==1:
        u=(sec-4.8)/4.8;ang=-.95+.30*u;dist=3.05;zoom=52
        off=Vector((dist*cos(ang),dist*sin(ang),2.78-.45*u));z=.36
    elif cut==2:
        u=(sec-9.6)/4.4;ang=1.85+.32*u;dist=3.75+.65*u;zoom=58
        off=Vector((dist*cos(ang),dist*sin(ang),1.90+.2*u));z=.40
    else:
        u=(sec-14)/4;ang=-.83-.28*u;dist=4.7+.5*u;zoom=53
        off=Vector((dist*cos(ang),dist*sin(ang),2.1+.8*u));z=.42
    cam.location=mid+off;target=mid+Vector((0,0,z));cam.rotation_euler=(target-cam.location).to_track_quat('-Z','Y').to_euler()
    data.lens=zoom;data.shift_x=-.14
    for p in ['location','rotation_euler']:cam.keyframe_insert(data_path=p,frame=frame)
    data.keyframe_insert(data_path='lens',frame=frame)
for obj in [bot,actor,*feet,gate,cam,data]:
    act=obj.animation_data.action
    for fc in act.fcurves:
        for key in fc.keyframe_points:key.interpolation='LINEAR'
s['影片']='等三拍｜行人折返，巡检车何时重新起步';s['来源']='ROS 双节点 CSV；几何与脚步仅示意，不是实车。'
s['输入_sha256']=json.dumps({str(p.relative_to(REPO)):digest(p) for p in [MAP,*[DATA/k/NEW/'轨迹.csv' for k in [NCASE,STAY]]]},ensure_ascii=False)
s.frame_set(1);bpy.context.preferences.filepaths.save_version=0
bpy.ops.wm.save_as_mainfile(filepath=str(Path(sys.argv[sys.argv.index('--')+1]).resolve()),compress=True)
