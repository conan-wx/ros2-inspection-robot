"""从真实 ROS 双节点冻结的三份航向日志原尺寸重绘；不插值角度、轨迹或签收。"""
import argparse,bisect,csv,hashlib,io,json,math,os,subprocess,sys
from functools import lru_cache
from pathlib import Path
sys.dont_write_bytecode=True
from PIL import Image,ImageDraw,ImageChops,ImageStat
from 绘图 import W,H,P,INK,LOW,PAPER,RULE,DARK,HOT,WHITE,FIELD,MINT,GOLD,FONTS,back,mapdraw,compass,txt,rr

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
DATA=ROOT/'试验结果/定向签收/ROS双节点'
MAP=ROOT/'程序源码/inspection_patrol/inspection_patrol/scene.json'
CASES=('仅到位','到位并对准','首点转向卡住')
FPS,N=20,580
MOVIE='到点之后看车头.mp4';PREVIEW='到点之后看车头预览.webp'
ARGS=['-nostdin','-hide_banner','-loglevel','error']
CODEC=['-an','-c:v','libx264','-threads','2','-preset','veryfast','-crf','16','-pix_fmt','yuv420p','-movflags','+faststart']
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def field(v):return None if v=='' else float(v)
class Run:
    def __init__(self,case):
        base=DATA/case;self.name=case
        with (base/'航向.csv').open(encoding='utf8',newline='') as f:
            self.rows=[{k:(v if k=='state' else field(v)) for k,v in r.items()} for r in csv.DictReader(f)]
        self.meta=json.loads((base/'指标.json').read_text(encoding='utf8'))
        self.ts=[r['t'] for r in self.rows];self.sign=[r for r in self.rows if r['signed']==1]
        assert self.ts==sorted(set(self.ts)) and len(self.rows)==self.meta['steps']
        assert len(self.sign)==self.meta['waypoints_reached']
        self.first_inside=next(k for k,r in enumerate(self.rows) if r['position_error_m']<=.095 and r['waypoint']==1)
        self.first_signed=next((k for k,r in enumerate(self.rows) if r['signed']),None)
        self.last=len(self.rows)-1
        for r in self.rows:
            e=(r['target_deg']-math.degrees(r['yaw'])+180)%360-180
            assert abs(abs(e)-abs(r['error_deg']))<1e-5
            if case=='到位并对准' and r['signed']:
                assert r['position_error_m']<=.095 and abs(r['error_deg'])<=5.000001 and abs(r['qualified_s']-.8)<1e-6
        if case=='首点转向卡住':
            assert not self.sign and self.meta['status']=='alignment_timeout'
            assert any(r['cmd_w']!=0 and r['applied_w']==0 for r in self.rows[self.first_inside:])
        else:assert len(self.sign)==4
    def at(self,t):return min(self.last,max(0,bisect.bisect_right(self.ts,t+1e-9)-1))
@lru_cache(maxsize=1)
def runs():return [Run(c) for c in CASES]
@lru_cache(maxsize=1)
def floor():return json.loads(MAP.read_text(encoding='utf-8'))
def pick(r,a,b,p):return r.at(r.ts[a]+(r.ts[b]-r.ts[a])*max(0,min(1,p)))
def section(f):
    a,b,c=runs();s=f/FPS
    if s<5.3:
        idx=pick(a,0,a.first_signed,min(1,s/3.85))
        return a,idx,1,'到了点，车头朝哪？','只要求到位的旧任务；右侧用新任务的目标方向作参照。'
    if s<15.0:
        qualified=next(i for i,r in enumerate(b.rows) if r['waypoint']==1 and r['position_error_m']<=.095 and abs(r['error_deg'])<=5.000001)
        if s<6.0:idx=b.first_inside
        elif s<10.7:
            idx=pick(b,b.first_inside,qualified,(s-6)/4.6)
        else:idx=pick(b,qualified,b.first_signed,(s-10.7)/3.15)
        return b,idx,2,'到位之后，再对准。','车心进圈，在原地转向；航向落进目标左右 5° 后开始计时。'
    if s<18.8:
        idx=pick(b,b.first_signed,b.last,(s-15)/3.45)
        return b,idx,3,'四个点，四次签收。','加速播放余下的路线。每个检查点都有自己的目标方向。'
    if s<25:
        # Independent failure run, not a continuation of the completed route.
        idx=pick(c,c.first_inside,c.last,(s-18.8)/4.9)
        return c,idx,4,'有转向指令，车头没转。','另一次试验：世界模型把首点圈内的实际角速度固定为零。'
    return None,None,5,'三个试次，同一张地图。','只到位与定向签收衡量的是不同任务；卡转组是人为设置的仿真反例。'
def strip(im,case,r,sim):
    d=ImageDraw.Draw(im);x=76;y=1022
    rr(d,(x,y,2483,1286),0,'#e2e9dd' if case!=4 else '#f0e2d1')
    if case==1:
        txt(im,111,1057,'只按位置签收',43,INK,'粗')
        txt(im,111,1140,'本组未要求车头方向，不计算定向停留时间。',32,LOW)
        txt(im,111,1207,'图中参考角以仓库地图的 +x 方向为 0°，逆时针为正。',27,LOW)
        txt(im,1640,1067,'本拍是否签收',28,LOW)
        txt(im,1640,1139,'已签收' if r['signed'] else '尚未签收',56,DARK if r['signed'] else INK,'粗')
    elif case==4:
        txt(im,111,1057,'卡转试验  /  本拍角速度',40,INK,'粗')
        txt(im,111,1145,'导航指令',30,LOW);txt(im,315,1137,f'{r["cmd_w"]:+.2f} rad/s',47,HOT,'数')
        txt(im,111,1214,'世界执行',30,LOW);txt(im,315,1206,f'{r["applied_w"]:+.2f} rad/s',47,INK,'数')
        txt(im,1251,1072,'首点圈内已经过',32,LOW);txt(im,1251,1139,f'{r["t"]-sim.ts[sim.first_inside]:.1f} s',63,INK,'数')
        txt(im,1850,1072,'本次状态',32,LOW);txt(im,1850,1148,'超时，未签收' if r['state']=='alignment_timeout' else '仍在尝试转向',49,HOT,'粗')
    else:
        inside=r['position_error_m']<=.095 and abs(r['error_deg'])<=5.000001
        q=float(r['qualified_s'] or 0);samples=min(9,round(q*10)+1) if inside else 0
        txt(im,111,1056,'连续合格时间',40,INK,'粗');txt(im,111,1130,f'{q:.1f}',79,DARK if inside else LOW,'数')
        txt(im,299,1170,'/ 0.8 s',40,LOW,'数')
        txt(im,595,1076,'每格代表一个连续的新时标，间隔 0.1 秒。',28,LOW)
        for j in range(9):
            l=597+j*109;on=j<samples
            rr(d,(l,1154,l+85,1224),6,DARK if on else '#ccd5c7')
            txt(im,l+42,1174,str(j+1),27,WHITE if on else LOW,'数','c')
        txt(im,1736,1067,'这一拍',31,LOW)
        state='签收' if r['signed'] else '圈内停留' if inside else '原地转向' if r['state']=='align' else '驶向检查点'
        txt(im,1736,1152,state,52,DARK if inside else INK,'粗')
def summary(im):
    d=ImageDraw.Draw(im); a,b,c=runs()
    for x,h in [(112,'试次'),(688,'仿真用时'),(1112,'首点签收时航向误差'),(1680,'签收瞬间朝向合格'),(2190,'签收点数')]:txt(im,x,376,h,33,LOW,'粗')
    d.line((76,446,2482,446),fill=RULE,width=3)
    for j,r in enumerate((a,b,c)):
        y=495+j*212;rr(d,(76,y,2483,y+174),7,('#e7e9de','#dbeadf','#efdfce')[j])
        txt(im,111,y+47,r.name,50,INK,'粗');txt(im,688,y+47,f'{r.ts[-1]:.1f} s',50,INK,'数')
        if r.sign:txt(im,1112,y+47,f'{r.sign[0]["error_deg"]:+.1f}°',52,DARK if j==1 else INK,'数')
        else:txt(im,1112,y+51,'未签收',43,HOT,'粗')
        within=sum(abs(v['error_deg'])<=5.000001 for v in r.sign)
        txt(im,1680,y+47,f'{within} / {len(r.sign)}' if r.sign else '—',51,DARK if j==1 else INK,'数')
        txt(im,2190,y+47,f'{len(r.sign)} / 4' ,51,INK,'数')
    txt(im,100,1163,'仅到位组按原任务完成 4/4；新任务还要朝对方向，并停够 0.8 秒。',40,INK,'粗')
    txt(im,100,1234,'“签收瞬间朝向合格”只看该时刻是否落进 ±5°，不等同于连续停留。',30,LOW)
def scene(f):
    if not 0<=f<N:raise ValueError(f)
    run,idx,k,title,sub=section(f);im=back(f,N,title,k,sub)
    if run is None:summary(im)
    else:
        r=run.rows[idx];mapdraw(im,run,idx,floor());compass(im,r,k==1);strip(im,k,r,run)
    return im
def fingerprint():
    import PIL
    files=[DATA/n/e for n in CASES for e in ('航向.csv','指标.json')]+[MAP,HERE/'绘图.py',HERE/'逐拍回放.py']
    facts={'帧尺寸':[W,H],'帧率':FPS,'帧数':N,'编码参数':CODEC,'FFmpeg':subprocess.check_output(['ffmpeg','-version'],text=True).splitlines()[0],
           'Pillow':PIL.__version__,'文件':{str(p.relative_to(ROOT)):sha(p) for p in files},'字体':{v.name:sha(v) for v in FONTS.values()}}
    return hashlib.sha256(json.dumps(facts,ensure_ascii=False,sort_keys=True).encode()).hexdigest(),facts
def probe(path):
    s=json.loads(subprocess.check_output(['ffprobe','-v','error','-count_frames','-show_streams','-of','json',str(path)]))['streams']
    assert len(s)==1 and (s[0]['codec_name'],s[0]['width'],s[0]['height'],s[0]['r_frame_rate'],int(s[0]['nb_read_frames']))==('h264',W,H,'20/1',N)
def encode(target):
    cmd=['ffmpeg',*ARGS,'-y','-f','rawvideo','-pixel_format','rgb24','-video_size',f'{W}x{H}','-framerate',str(FPS),'-i','pipe:0',*CODEC,str(target)]
    with subprocess.Popen(cmd,stdin=subprocess.PIPE) as p:
        for i in range(N):p.stdin.write(scene(i).tobytes())
        p.stdin.close()
        if p.wait():raise RuntimeError('视频编码失败')
def checkframes():
    for i in (82,180,249,354,436,495,536):
        b=subprocess.check_output(['ffmpeg',*ARGS,'-i',str(HERE/MOVIE),'-vf',f'select=eq(n\\,{i})','-frames:v','1','-threads','1','-c:v','png','-f','image2pipe','pipe:1'])
        with Image.open(io.BytesIO(b)) as x:
            d=ImageChops.difference(x.convert('RGB'),scene(i));mse=sum(ImageStat.Stat(d).sum2)/(3*W*H)
            psnr=10*math.log10(255**2/mse) if mse else float('inf');print(f'{i}: {psnr:.2f} dB')
            if psnr<30:raise ValueError('重绘图与编码帧差异过大')
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('输出',type=Path,nargs='?');p.add_argument('--帧',type=int,nargs='+');p.add_argument('--核对原片',action='store_true');p.add_argument('--对画面',action='store_true');a=p.parse_args()
    if a.核对原片 or a.对画面:
        old=json.loads((HERE/'输入指纹.json').read_text())
        for name,expected in old['文件'].items():assert sha(ROOT/name)==expected,name
        ref=json.loads((HERE/'成片指纹.json').read_text())
        for name,entry in ref.items():assert sha(HERE/name)==entry['sha256'] and (HERE/name).stat().st_size==entry['字节']
        probe(HERE/MOVIE)
        with Image.open(HERE/PREVIEW) as im:assert im.is_animated and im.size==(768,432) and im.n_frames>2
        if a.对画面:checkframes()
        return
    if a.输出 is None or a.输出.resolve()==HERE or HERE in a.输出.resolve().parents:p.error('请指定源目录外的输出目录')
    key,facts=fingerprint()
    out=a.输出.resolve()/key;out.mkdir(parents=True,exist_ok=True)
    (out/'输入指纹.json').write_text(json.dumps({'指纹':key,**facts},ensure_ascii=False,indent=2)+'\n')
    if a.帧:
        for i in a.帧:scene(i).save(out/f'{i:04d}.png')
    else:
        tmp=out/'待核验.mp4';encode(tmp);probe(tmp);os.replace(tmp,out/MOVIE)
        subprocess.run(['ffmpeg',*ARGS,'-y','-i',str(out/MOVIE),'-vf','fps=3,scale=768:432:flags=lanczos','-an','-c:v','libwebp_anim','-quality','72','-compression_level','4','-threads','2','-loop','0',str(out/PREVIEW)],check=True)
    print(out)
if __name__=='__main__':main()
