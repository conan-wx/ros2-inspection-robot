"""每个场景及输入组合独享缓存目录；渲染完整 JPEG 后原子替换。"""
import bpy,hashlib,json,sys,os
from pathlib import Path
s=bpy.context.scene
args=sys.argv[sys.argv.index('--')+1:];cache=Path(args[0]).resolve()
here=Path(__file__).resolve().parent;sys.path.insert(0,str(here.parent))
from 读轨迹 import digest,REPO
source=json.loads(s['输入_sha256'])
assert all(digest(REPO/k)==v for k,v in source.items()),'CSV 或地图变更，请重新生成 .blend'
inputs=dict(scene=digest(bpy.data.filepath),source=source,script=digest(__file__),blender=bpy.app.version_string,settings='2560x1440/JPEG94/FXAA')
key=hashlib.sha256(json.dumps(inputs,sort_keys=True).encode()).hexdigest()
folder=cache/key;folder.mkdir(exist_ok=True,parents=True);(folder/'帧来源.json').write_text(json.dumps(inputs,ensure_ascii=False,indent=2))
for f in map(int,args[1:]):
    assert 1<=f<=s.frame_end;p=folder/f'{f:04d}.jpg'
    if p.exists():
        with p.open('rb') as fd:
            fd.seek(-2,2)
            if fd.read()==b'\xff\xd9':continue
    tmp=folder/f'.{f:04d}.part.jpg';s.frame_set(f);s.render.filepath=str(tmp);bpy.ops.render.render(write_still=True);os.replace(tmp,p)
print('V8_FRAME_DIR='+str(folder))
