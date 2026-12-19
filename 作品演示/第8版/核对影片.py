"""核对发布文件、输入数据、视频流及帧数；不把重编码后的字节差异等同于控制逻辑差异。"""
import json,subprocess,hashlib
from pathlib import Path
BASE=Path(__file__).resolve().parent
ROOT=BASE.parents[1]
def check(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for q in iter(lambda:f.read(1048576),b''):h.update(q)
    return h.hexdigest()
def main():
    catalog=json.loads((BASE/'文件指纹.json').read_text())
    for name,value in catalog['sha256'].items():assert check(ROOT/name)==value,name
    for name,fps,n in [('三维短片/等三拍.mp4','16/1',288),('原生仿真/一拍和三拍.mp4','20/1',480)]:
        p=BASE/name;z=json.loads(subprocess.check_output(['ffprobe','-v','error','-show_streams','-of','json',p]))['streams']
        assert len(z)==1,(name,'音轨或附加轨道');s=z[0];assert (s['codec_name'],s['width'],s['height'],s['avg_frame_rate'],int(s['nb_frames']))==('h264',2560,1440,fps,n),name
        print(name,s['width'],s['height'],s['nb_frames'],'帧 / 无声')
    print('输入与发布产物指纹匹配。')
if __name__=='__main__':main()
