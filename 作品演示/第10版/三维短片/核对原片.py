"""从编码后文件实际解码，校验流、每一帧以及动态封面的尺寸。"""
from pathlib import Path
import json,subprocess,sys
from PIL import Image
HERE=Path(__file__).resolve().parent
mp4=HERE/'到点还得对准.mp4';webp=HERE/'到点还得对准预览.webp'
p=json.loads(subprocess.check_output(['ffprobe','-v','error','-show_streams','-of','json',str(mp4)]))
assert len(p['streams'])==1
s,=p['streams'];assert (s['codec_type'],s['codec_name'],s['width'],s['height'],s['r_frame_rate'],int(s['nb_frames']))==('video','h264',2560,1440,'16/1',288)
assert abs(float(s['duration'])-18)<1e-4
raw=subprocess.check_output(['ffmpeg','-v','error','-threads','2','-i',str(mp4),'-f','framemd5','-threads','2','-'],text=True)
md=[line.rsplit(',',1)[-1].strip() for line in raw.splitlines() if line and not line.startswith('#')]
assert len(md)==288 and len(set(md))==288,(len(md),len(set(md)))
with Image.open(webp) as im:
    assert im.size==(768,432) and im.n_frames==54
print('原片：18 秒，2560×1440，288 幅不同的画面；只有 H.264 视频，未含音轨。预览：54 幅。')
