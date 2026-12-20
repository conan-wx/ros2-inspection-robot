"""核对随仓库发布的原片及可点击预览；--对画面 从原生日志重绘六个画面。"""
import argparse, hashlib, io, json, math, subprocess, sys
from pathlib import Path
from PIL import Image, ImageChops, ImageStat
sys.dont_write_bytecode=True
from 逐拍回放 import HERE,MOVIE,PREVIEW,check,scene
def verify():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--对画面',action='store_true');a=p.parse_args()
    meta=json.loads((HERE/'成片指纹.json').read_text())
    for name,ref in meta['交付文件'].items():
        file=HERE/name
        assert hashlib.sha256(file.read_bytes()).hexdigest()==ref['sha256'] and file.stat().st_size==ref['字节'],f'文件与发布时不同：{name}'
    check(HERE/MOVIE)
    with Image.open(HERE/PREVIEW) as im:
        assert im.is_animated and im.n_frames>2 and im.size==(768,432)
    print('随库 MP4 及预览指纹一致，视频 560 帧、2560 × 1440、20 fps，无音轨。')
    if a.对画面:
        for f in (75,91,253,285,377,474):
            out=subprocess.check_output(['ffmpeg','-v','error','-i',str(HERE/MOVIE),'-vf',f'select=eq(n\\,{f})','-frames:v','1','-threads','1','-c:v','png','-f','image2pipe','pipe:1'])
            with Image.open(io.BytesIO(out)) as decoded:
                diff=ImageChops.difference(decoded.convert('RGB'),scene(f))
                mse=sum(ImageStat.Stat(diff).sum2)/(3*diff.width*diff.height)
            db=10*math.log10(255**2/mse) if mse else float('inf')
            print(f'帧 {f:3d}    {db:5.1f} dB')
            if db<30:raise SystemExit('重绘差别较大；核对轨迹、脚本、字体与 Pillow 版本')
if __name__=='__main__':verify()
