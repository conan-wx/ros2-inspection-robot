"""用已烘焙关键帧的 .blend 渲染一段；端点均包含。"""
import argparse,sys
from pathlib import Path
import bpy
p=argparse.ArgumentParser();p.add_argument('folder',type=Path);p.add_argument('first',type=int);p.add_argument('last',type=int)
a=p.parse_args(sys.argv[sys.argv.index('--')+1:]);s=bpy.context.scene
if not 1<=a.first<=a.last<=480:p.error('本片帧号为 1 到 480')
a.folder.mkdir(exist_ok=True,parents=True)
for f in range(a.first,a.last+1):
    dest=a.folder/f'{f:04d}.jpg'
    if dest.exists():
        try:
            with dest.open('rb') as h:
                h.seek(-2,2)
                if h.read()==b'\xff\xd9':continue
        except OSError:pass
    s.frame_set(f);s.render.image_settings.file_format='JPEG';s.render.filepath=str(dest.resolve());bpy.ops.render.render(write_still=True)
