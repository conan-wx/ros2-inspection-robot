"""从已保存的 Blender 场景出原幅 JPEG；相同源和设置才允许续跑。"""
import bpy,sys,json,hashlib,os
from pathlib import Path
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE))
from 观测时轴 import N,digest,hashes
s=bpy.context.scene;assert (s.render.resolution_x,s.render.resolution_y,s.render.resolution_percentage)==(2560,1440,100)
sig=hashes();assert json.loads(s['输入指纹'])==sig,'冻结数据已经变化，请从新输入重建场景'
rec=dict(场景=digest(bpy.data.filepath),输入=sig,渲染脚本=digest(__file__),版本=bpy.app.version_string,设置='BE工作台 / FXAA / 2K / JPEG97')
args=sys.argv[sys.argv.index('--')+1:];out=Path(args[0]).resolve()/hashlib.sha256(json.dumps(rec,sort_keys=True).encode()).hexdigest();out.mkdir(exist_ok=True,parents=True)
(out/'来源.json').write_text(json.dumps(rec,ensure_ascii=False,indent=2))
for f in (range(1,N+1) if args[1]=='all' else list(map(int,args[1:]))):
    assert 1<=f<=N;dst=out/f'{f:04d}.jpg'
    if dst.exists():
        with dst.open('rb') as h:
            h.seek(-2,2)
            if h.read()==b'\xff\xd9':continue
    tmp=out/f'.{f:04d}.{os.getpid()}.jpg';s.frame_set(f);s.render.filepath=str(tmp);bpy.ops.render.render(write_still=True);os.replace(tmp,dst)
print('FRAME_DIR='+str(out))
