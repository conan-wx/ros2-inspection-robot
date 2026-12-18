"""把场景坐标投影到本片每一帧，图签的引线跟随实物位置。"""
import bpy,sys,json
from pathlib import Path
from bpy_extras.object_utils import world_to_camera_view
from mathutils import Vector
here=Path(__file__).resolve().parent;sys.path[:0]=[str(here),str(here.parent/'原生仿真')]
from 跟拍时间 import frame_at,COUNT
from 轨迹读数 import load,obstacles
s=bpy.context.scene;out={}
for f in range(1,COUNT+1):
    k,t,chapter=frame_at(f);b=load(k);off=30 if k=='gate' else 0;s.frame_set(f);out[f]=[]
    for x,y in obstacles(b[2][0]):
        v=world_to_camera_view(s,s.camera,Vector((off+x,y,.38)));out[f].append([round(v.x*2560,1),round((1-v.y)*1440,1)])
Path(sys.argv[sys.argv.index('--')+1]).write_text(json.dumps(out,separators=(',',':')))
