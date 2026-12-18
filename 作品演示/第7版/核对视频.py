"""核对输入数据、成片规格、全片解码和动图帧数。仓库根目录或任意目录运行。"""
import argparse,hashlib,json,subprocess,sys
from pathlib import Path
from PIL import Image
here=Path(__file__).resolve().parent;sys.path.insert(0,str(here/'原生仿真'))
from 轨迹读数 import ROOT,cases,load
def digest(p):
    h=hashlib.sha256()
    with p.open('rb') as f:
        for c in iter(lambda:f.read(1<<20),b''):h.update(c)
    return h.hexdigest()
def inputs():
    files=set()
    for k,v in cases().items():
        d=Path(v['dir']);files.update([d/'指标.json',d/'轨迹.csv',Path('程序源码/inspection_patrol/inspection_patrol')/(load(k)[1]['map']+'.json')])
    return {str(p):digest(ROOT/p) for p in sorted(files)}
def cr(cmd):return subprocess.run(cmd,check=True,capture_output=True).stdout
def media():
    checks=[]
    for folder,title,fps,num in [('原生仿真','一次绕行与两次绕行',24,648),('三维短片','旁路也被堵住以后',15,270)]:
        p=here/folder/(title+'.mp4');w=p.with_name(title+'预览.webp')
        ss=json.loads(cr(['ffprobe','-v','error','-show_streams','-of','json',str(p)]))['streams']
        assert len(ss)==1 and ss[0]['codec_type']=='video' and ss[0]['codec_name']=='h264', p
        s=ss[0];assert (s['width'],s['height'],s['avg_frame_rate'],int(s['nb_frames']))==(2560,1440,f'{fps}/1',num),p
        assert abs(float(s['duration'])-num/fps)<1e-5
        # framemd5 解码所有帧。静态终态允许实际像素重复，非条件制造的运动也不会被记作新帧。
        frames=cr(['ffmpeg','-v','error','-xerror','-threads','2','-i',str(p),'-an','-f','framemd5','-threads','1','-'])
        hashes=[line.rsplit(b',',1)[1].strip() for line in frames.splitlines() if not line.startswith(b'#')]
        assert len(hashes)==num
        im=Image.open(w);assert im.is_animated and im.n_frames>25 and im.width==768
        checks.append({'片名':title,'尺寸':[s['width'],s['height']],'音轨':0,'总帧':num,'帧率':fps,'解码后不同帧':len(set(hashes)),'预览帧':im.n_frames,'SHA256':digest(p)})
    return checks
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--write-inputs',action='store_true');a=p.parse_args()
    sig=here/'输入指纹.json'
    if a.write_inputs:sig.write_text(json.dumps(inputs(),ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    else:
        assert inputs()==json.loads(sig.read_text()),'地图或输入数据与成片不一致'
        print(json.dumps(media(),indent=2,ensure_ascii=False))
