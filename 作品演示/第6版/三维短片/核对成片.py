"""检查两部成片的编码、音轨和时长；可逐张验证 Blender 的原尺寸渲染。"""
import argparse,hashlib,json,subprocess
from pathlib import Path
from PIL import Image
d=Path(__file__).resolve().parent;p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--frames',type=Path,help='分段渲染.py 的 JPEG 输出目录')
a=p.parse_args()
for file,fps,frames,seconds in [
    (d/'通道堵住以后.mp4',15,300,20),
    (d.parent/'原生仿真'/'固定占道对照.mp4',24,624,26),
]:
    q=json.loads(subprocess.check_output(['ffprobe','-v','error','-show_format','-show_streams','-of','json',str(file)]))
    assert len(q['streams'])==1
    v=q['streams'][0]
    assert (v['codec_type'],v['codec_name'],v['width'],v['height'])==('video','h264',2560,1440)
    # FFmpeg 对保留 JPEG 完整亮度范围的 H.264 4:2:0 报告为 yuvj420p。
    assert v['pix_fmt'] in ('yuv420p','yuvj420p')
    assert (v['avg_frame_rate'],int(v['nb_frames']),float(q['format']['duration']))==(f'{fps}/1',frames,float(seconds))
    print(f'{file.name}: 2560×1440 / {fps} 帧每秒 / {frames} 帧 / {seconds} 秒 / 无音轨 / SHA256 {hashlib.sha256(file.read_bytes()).hexdigest()}')
if a.frames:
    seen=set()
    for i in range(1,301):
        f=a.frames/f'{i:04d}.jpg'
        with Image.open(f) as im:
            assert im.size==(2560,1440)
            im.load()
        seen.add(hashlib.sha256(f.read_bytes()).digest())
    print(f'300 幅原尺寸渲染；其中 {len(seen)} 幅 JPEG 内容不同')
