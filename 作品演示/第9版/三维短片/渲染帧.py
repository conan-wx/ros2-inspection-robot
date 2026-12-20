"""从 .blend 渲染原生 2560×1440，按场景、数据、Blender 版本和设置隔离帧。"""
from pathlib import Path
import bpy,os,sys,json,hashlib
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE))
from 数据时轴 import digest,fingerprints,N
s=bpy.context.scene
assert s.render.resolution_x==2560 and s.render.resolution_y==1440 and s.render.resolution_percentage==100
data=fingerprints();assert json.loads(s['输入指纹'])==data,'输入不再匹配，请重建场景'
p=dict(场景=digest(bpy.data.filepath),输入=data,渲染器=bpy.app.version_string,脚本=digest(__file__),设定='工作台 FXAA 2560x1440 JPEG96')
args=sys.argv[sys.argv.index('--')+1:];folder=Path(args[0]).resolve()/hashlib.sha256(json.dumps(p,sort_keys=True).encode()).hexdigest();folder.mkdir(exist_ok=True,parents=True)
(folder/'来源.json').write_text(json.dumps(p,indent=2,ensure_ascii=False))
for f in (range(1,N+1) if args[1]=='all' else list(map(int,args[1:]))):
    assert 1<=f<=N;dst=folder/f'{f:04d}.jpg'
    if dst.exists():
        with dst.open('rb') as h:
            h.seek(-2,2)
            if h.read()==b'\xff\xd9':continue
    s.frame_set(f);tmp=folder/f'.{f:04d}.{os.getpid()}.jpg';s.render.filepath=str(tmp);bpy.ops.render.render(write_still=True);os.replace(tmp,dst)
print('FRAME_DIR='+str(folder))
