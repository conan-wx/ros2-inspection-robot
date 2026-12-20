"""独立搭建实验台，关键帧来自 ROS 两节点的时序记录。"""
import bpy,math,json,sys
from pathlib import Path
from mathutils import Vector
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE));bpy.ops.wm.read_factory_settings(use_empty=True)
from 展台 import *
s=bpy.context.scene;s.render.engine='BLENDER_WORKBENCH';s.render.resolution_x=2560;s.render.resolution_y=1440;s.render.resolution_percentage=100;s.render.fps=16;s.frame_start=1;s.frame_end=288
s.render.image_settings.file_format='JPEG';s.render.image_settings.quality=96;s.display.render_aa='FXAA'
s.world=bpy.data.worlds.new('薄雾工作间');s.world.color=(.055,.081,.086)
s.view_settings.view_transform='Standard'
sh=s.display.shading; sh.light='STUDIO';sh.studio_light='paint.sl';sh.studiolight_rotate_z=1.46;sh.color_type='MATERIAL';sh.background_type='WORLD';sh.show_shadows=True;sh.shadow_intensity=.31;sh.show_cavity=False;sh.show_specular_highlight=True
bot,wheels,lamps,hands,pulse=parts()
camdata=bpy.data.cameras.new('摄影机 / 连续变焦');cam=bpy.data.objects.new('摄影机',camdata);s.collection.objects.link(cam);s.camera=cam
camdata.lens=55;camdata.sensor_width=36;camdata.clip_start=.02;camdata.clip_end=200
bot['说明']='车位以仿真坐标(3, 2.05)m为局部原点；正向轨迹投到本台正X，等比3.4倍。';bot['比例']=3.4
for o in hands:o['说明']='左下近表：每圈1仿真秒，4.9秒归零。右后表：每圈1墙钟秒，第49拍当前试次首次发布机会归零。'
def shot(part,u):
    # 为视觉连续性各段有轻微跟移；分镜边界允许跳切。
    key=[
     ((-.57,-.05,.49),(-4.40,-7.15,4.75),49, (-.38,-.02,.45),(-3.60,-7.05,4.78),52),
     ((.20,.22,.25),(-.99,-6.6,7.55),60, (.26,.23,.25),(-.54,-6.52,7.67),61),
     ((-.64,-.33,.40),(-2.82,-4.79,3.73),55, (-.65,-.25,.40),(-2.40,-4.83,3.95),57),
     ((.14,.14,.29),(3.35,-7.1,7.8),51, (.12,.12,.27),(3.82,-6.92,7.9),52)]
    a,off,z,b,end,zz=key[part]
    u=min(1,max(0,u));u=u*u*(3-2*u);target=Vector(a).lerp(Vector(b),u)
    cam.location=target+Vector(off).lerp(Vector(end),u);cam.rotation_euler=(target-cam.location).to_track_quat('-Z','Y').to_euler()
    camdata.lens=z+(zz-z)*u;camdata.shift_y=-.015
def adjust(q):
    bot.location=(-1.31+3.4*(q['y']-2.05),.40-3.4*(q['x']-3),.087)
    bot.rotation_euler[2]=q['yaw']-pi/2
    for wheel in wheels:wheel.rotation_euler[1]=3.4*(q['y']-2.05)/.264
    for j,lamp in enumerate(lamps):
        # 不跨反例边界保留信号；没有数据时刻不让按钮“补亮”。
        lamp.scale=(1,1,1) if q['seen'][j] else (.001,.001,.001)
    hands[0].rotation_euler[2]=-2*pi*(q['sim']-4.9);hands[1].rotation_euler[2]=-2*pi*q['wait']
    p=q['pulse'];pulse.scale=(p,p,1) if p>0 else (.001,.001,.001)
    shot(q['part'],q['u'])
def insert(o,path,k,interp='LINEAR'):
    o.keyframe_insert(data_path=path,frame=k)
def run():
    from 数据时轴 import sample,fingerprints,digest
    args=sys.argv[sys.argv.index('--')+1:]
    if '--构图' in args: # 仅调机用：不会保存为发布场景，也不写数字图签。
        for idx in range(4):
            q=dict(x=3,y=2.05,yaw=pi/2,seen=[True,True,False],sim=4.9,wait=.13,pulse=0,part=idx,u=.5);adjust(q)
            s.render.resolution_percentage=36;s.render.filepath=str(Path(args[-1]).resolve()/f'构图{idx}.jpg');bpy.ops.render.render(write_still=True)
        return
    for k in range(1,s.frame_end+1):
        q=sample(k);adjust(q)
        for o,path in [(bot,'location'),(bot,'rotation_euler'),(cam,'location'),(cam,'rotation_euler'),(camdata,'lens'),(pulse,'scale')]:
            insert(o,path,k)
        for o in wheels+hands:insert(o,'rotation_euler',k)
        for o in lamps:insert(o,'scale',k)
    for o in [bot,cam,camdata,pulse,*hands,*lamps,*wheels]:
        for fc in o.animation_data.action.fcurves:
            for p in fc.keyframe_points:p.interpolation='CONSTANT' if o in lamps else 'LINEAR'
    s['输入指纹']=json.dumps(fingerprints(),ensure_ascii=False,sort_keys=True);s['画面']='计时展台是机制示意，不是实物和真实激光。车心与触点读取双节点记录。'
    s.frame_set(1);bpy.context.preferences.filepaths.save_version=0;bpy.ops.wm.save_as_mainfile(filepath=str(Path(args[-1]).resolve()),compress=True)
if __name__=='__main__':run()
