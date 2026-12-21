"""建模和逐帧布置。可用 --调机 单独检查四个机位，不会产生发布场景。"""
from pathlib import Path
import sys,math,json,bpy
from math import pi
from mathutils import Vector
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE));bpy.ops.wm.read_factory_settings(use_empty=True)
from 造型 import make
s=bpy.context.scene;s.render.engine='BLENDER_WORKBENCH';s.render.resolution_x=2560;s.render.resolution_y=1440;s.render.resolution_percentage=100;s.render.fps=16;s.frame_start=1;s.frame_end=288
s.render.image_settings.file_format='JPEG';s.render.image_settings.quality=97;s.display.render_aa='FXAA'
s.world=bpy.data.worlds.new('冷灰摄影棚');s.world.color=(.065,.095,.11);s.view_settings.view_transform='Standard'
sh=s.display.shading;sh.light='STUDIO';sh.studio_light='paint.sl';sh.studiolight_rotate_z=1.85;sh.color_type='MATERIAL';sh.background_type='WORLD';sh.show_shadows=True;sh.shadow_intensity=.34;sh.show_cavity=False;sh.show_specular_highlight=True
bot,dial,needle,lamps=make()
camdata=bpy.data.cameras.new('工位摄影机');cam=bpy.data.objects.new('摄影机',camdata);s.collection.objects.link(cam);s.camera=cam
camdata.lens=51;camdata.sensor_width=36;camdata.clip_start=.01;camdata.clip_end=250
bot['单位']='局部坐标：首站为原点；目标航向是+X；1米=2.7场景单位。车壳是示意造型，不按实物尺寸。'
def shot(part,u):
    # 镜头保持屏幕空间的色标一致，第三镜伸向货架顶部的九个灯位。
    key=[
      ((.30,.03,.40),(-4.1,-5.2,4.2),50, (.38,.04,.41),(-3.5,-5.5,4.35),53),
      ((.31,.05,.37),(-2.27,-1.52,6.56),52,(.37,.05,.36),(-1.60,-1.66,6.60),54),
      ((.78,.06,.63),(-3.29,-5.18,5.05),43,(.96,.08,.76),(-3.07,-5.10,4.90),47),
      ((.22,.10,.36),(-4.05,-2.79,4.21),51,(.31,.08,.37),(-3.82,-3.04,4.25),53)
    ]
    a,b,z,c,d,zz=key[part];u=max(0,min(1,u));u=u*u*(3-2*u)
    focus=Vector(a).lerp(Vector(c),u);cam.location=focus+Vector(b).lerp(Vector(d),u);cam.rotation_euler=(focus-cam.location).to_track_quat('-Z','Y').to_euler();camdata.lens=z+(zz-z)*u;camdata.shift_y=-.025
def setq(q):
    bot.location=(q['lx'],q['ly'],.006);bot.rotation_euler[2]=q['rz']
    dial.location=(q['lx'],q['ly'],0);needle.rotation_euler[2]=q['rz']
    for j,l in enumerate(lamps):l.scale=(1,1,1) if j<q['count'] else (.001,.001,.001)
    shot(q['part'],q['u'])
def main():
    args=sys.argv[sys.argv.index('--')+1:]
    if args[0]=='--调机':
        s.render.resolution_percentage=36
        for j in range(4):
            setq(dict(lx=.04,ly=.20,rz=-1.56 if j in (0,3) else -.31 if j==1 else -.078,count=8 if j==2 else 0,part=j,u=.5))
            s.render.filepath=str(Path(args[1])/f'机位{j}.jpg');bpy.ops.render.render(write_still=True)
        return
    from 观测时轴 import sample,hashes
    for k in range(1,289):
        setq(sample(k))
        for o,path in [(bot,'location'),(bot,'rotation_euler'),(dial,'location'),(needle,'rotation_euler'),(cam,'location'),(cam,'rotation_euler'),(camdata,'lens')]+[(l,'scale') for l in lamps]:
            o.keyframe_insert(data_path=path,frame=k)
    for ob in [bot,dial,needle,cam,camdata,*lamps]:
        for fc in ob.animation_data.action.fcurves:
            for key in fc.keyframe_points:key.interpolation='LINEAR' if ob in (cam,camdata) else 'CONSTANT'
    s['输入指纹']=json.dumps(hashes(),sort_keys=True,ensure_ascii=False);s['装置说明']='靶标和角尺是航向判据的三维示意物，不是相机、标记识别或真实硬件。'
    s.frame_set(1);bpy.context.preferences.filepaths.save_version=0;bpy.ops.wm.save_as_mainfile(filepath=str(Path(args[0]).resolve()),compress=True)
if __name__=='__main__':main()
