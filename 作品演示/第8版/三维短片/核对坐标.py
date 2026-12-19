"""打开成片使用的 .blend 后运行；在全部 288 帧把相机旁的两个运动根与原始 CSV 对齐。"""
import bpy,math,sys,json
from pathlib import Path
here=Path(__file__).resolve().parent;sys.path.insert(0,str(here.parent))
from 读轨迹 import *
s=bpy.context.scene;assert (s.render.resolution_x,s.render.resolution_y,s.render.resolution_percentage)==(2560,1440,100)
assert s.frame_end==288 and s.render.fps==16 and s.render.engine=='BLENDER_WORKBENCH'
p=bpy.data.objects['巡检车｜轨迹中的车心'];h=bpy.data.objects['行人｜世界真值（仅用于绘图）']
maxerr=0
for n in range(1,289):
    case,t,cut=frame_t((n-1)/16,True);v=pose(case,NEW,t);s.frame_set(n)
    maxerr=max(maxerr,abs(p.location.x-v[0]),abs(p.location.y-v[1]),abs(p.rotation_euler.z-v[2]),abs(h.location.x-v[3]),abs(h.location.y-v[4]))
assert maxerr<1.e-5,maxerr
for k,v in json.loads(s['输入_sha256']).items():assert digest(REPO/k)==v,k
print('288 帧车心、航向和行人圆心已核对；坐标/角度最大差：',maxerr)
