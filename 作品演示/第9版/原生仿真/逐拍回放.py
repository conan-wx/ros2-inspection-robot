#!/usr/bin/env python3
"""复放两节点日志，不启动也不代替 ROS 控制器。输出目录按输入/脚本/字体/编码参数隔离。"""
from pathlib import Path
from functools import lru_cache
import argparse, bisect, csv, hashlib, json, os, subprocess, sys, shutil
from 绘图 import (W,H,P,INK,LOW,RULE,TEAL,MINT,CANVAS,WHT,CORAL,DARK_TEAL,BRICK,
                  FONTS,background,fullmap,word,line,rr,pill,top,mapdraw,clocks,labels,attempts,footer,Image,ImageDraw)
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
DATA=ROOT/'试验结果'/'第三拍迟到'
NAMES=('正常发送','暂扣后补到','永久缺测')
FILES=('传输.csv','导航.csv','轨迹.csv','指标.json')
TARGET=49
STAMP=4_900_000_000
FPS,N=20,560
MOVIE='停住的仿真时钟.mp4'
PREVIEW='停住的仿真时钟预览.webp'
PROG=['-hide_banner','-loglevel','error']
CODEC=['-an','-c:v','libx264','-preset','veryfast','-threads','2','-crf','17','-pix_fmt','yuv420p','-movflags','+faststart']
def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        while d:=f.read(2**20):h.update(d)
    return h.hexdigest()
def csv_rows(path):
    with path.open(encoding='utf-8',newline='') as f:return list(csv.DictReader(f))
def fingerprint():
    files=[DATA/n/file for n in NAMES for file in FILES]+[HERE/'绘图.py',HERE/'逐拍回放.py',ROOT/'程序源码/inspection_patrol/inspection_patrol/junction.json']
    ff=subprocess.check_output(['ffmpeg','-version'],text=True).splitlines()[0]
    import PIL
    facts={'帧尺寸':[W,H],'帧率':FPS,'帧数':N,'编码参数':CODEC,'ffmpeg':ff,'Pillow':PIL.__version__,
           '文件':{str(x.relative_to(ROOT)):sha(x) for x in files},'字体':{p.name:sha(p) for p in FONTS.values()}}
    digest=hashlib.sha256(json.dumps(facts,sort_keys=True,ensure_ascii=False).encode()).hexdigest()
    return digest,facts
def pluck(rr,ev,step=TARGET):return [r for r in rr if r['event']==ev and int(r['step'])==step and int(r['stamp_ns'])==round(step*.1*1e9)]
def ts(r):return int(r['wall_ns'])
class Run:
    def __init__(self,i):
        self.name=NAMES[i];p=DATA/self.name;self.w=csv_rows(p/'传输.csv');self.nav=csv_rows(p/'导航.csv');self.tr=csv_rows(p/'轨迹.csv');self.metrics=json.loads((p/'指标.json').read_text())
        self.idx={round(float(r['t'])*10):r for r in self.tr}
        self.woff=pluck(self.w,'offer')
        self.offer=tuple(dict(time=ts(r),attempt=int(r['offer']),sent=r['detail'] in ('release_duplicate','sent')) for r in self.woff)
        self.pubs=pluck(self.w,'scan_published');self.steps=pluck(self.nav,'controller_step')
        self.applies=pluck(self.w,'apply');self.drops=pluck(self.w,'timeout')
        self.done=ts((self.applies or self.drops)[0]);self.start=ts(self.woff[0])
        assert len(self.applies)+len(self.drops)==1 and self.done>=self.start
        assert int(self.idx[48]['clear_count'])==2 and self.woff[0]['last_clear_count']=='2'
        assert all(r['x']==self.woff[0]['x'] and r['y']==self.woff[0]['y'] for r in self.woff)
        assert all(b['time']>=a['time'] for a,b in zip(self.offer,self.offer[1:]))
        self.last=(self.drops or self.applies)[0]
        self.send_times=[ts(r) for r in self.pubs];self.cal_times=[ts(r) for r in self.steps];self.apply_times=[ts(r) for r in self.applies]
        self.offer_times=[e['time'] for e in self.offer]
        self.event_times=sorted({ts(e) for side in (self.w,self.nav) for e in side if int(e['step'])==49 and ts(e)>=self.start})
        self.pub_by_offer={}
        for e in self.pubs:self.pub_by_offer.setdefault(int(e['offer']),ts(e))
        if i in (0,1):assert len(self.steps)==1 and len(self.applies)==1 and self.idx[49]['clear_count']=='3'
        if i==1:assert len(self.offer)>=9 and all(not e['sent'] for e in self.offer[:8]) and self.offer[8]['sent'] and sum(int(r['offer'])==9 for r in self.pubs)==2
        if i==2:assert self.drops and not self.pubs and not self.steps and not self.applies and self.metrics['status']=='feedback_timeout'
    def ms(self,t):return (t-self.start)/1e6
    def ms_end(self):return self.ms(self.done)
    def clear_seen(self,t):
        return int(self.idx[49]['clear_count']) if self.steps and t>=ts(self.steps[0]) else int(self.idx[48]['clear_count'])
    @lru_cache(maxsize=600)
    def later(self,k):
        ev=pluck(self.w,'apply',k)
        return ts(ev[0]) if ev else None
@lru_cache(maxsize=1)
def floorplan():return json.loads((ROOT/'程序源码/inspection_patrol/inspection_patrol/junction.json').read_text())
@lru_cache(maxsize=1)
def runs():return [Run(i) for i in range(3)]
def lerp(a,b,p):return round(a+(b-a)*max(0,min(1,p)))
def until(seq,time):return bisect.bisect_right(seq,time)
def summary(im,allruns):
    im=Image.new('RGB',(W,H),P);d=ImageDraw.Draw(im)
    d.rectangle((0,0,W,74),fill=INK);word(im,75,21,'巡检手记    /    三组双节点试验',29,WHT,'粗');word(im,2480,21,'对照记录',29,WHT,align='r')
    word(im,75,126,'等过多久，和走过几拍，是两件事。',76,INK,'题')
    word(im,75,251,'本次记录：同一条巡检路线，同一拍激光扫描。只改发送时机。',37,LOW)
    y=385
    for x,t in ((90,'第 49 拍'),(660,'实际发送'),(1176,'控制器计算'),(1730,'世界配对执行'),(2200,'巡检点')):
        word(im,x,y,t,32,LOW,'粗')
    for i,r in enumerate(allruns):
        topy=480+i*192;co=[DARK_TEAL,DARK_TEAL,BRICK][i];bg=['#e3e9dc','#d9eee1','#efdfd2'][i]
        rr(d,(73,topy,2483,topy+160),10,bg)
        word(im,91,topy+44,r.name,53,INK,'粗')
        if i<2:
            val=f"{len(r.pubs)} 份"; sub='同一仿真时标'
        else:val='0 份';sub='本拍无扫描'
        word(im,660,topy+32,val,50,co,'粗');word(im,660,topy+104,sub,25,LOW)
        word(im,1176,topy+46,f"{len(r.steps)} 次",51,co,'粗')
        word(im,1730,topy+46,f"{len(r.applies)} 次",51,co,'粗')
        word(im,2200,topy+45,f"{r.metrics['waypoints_reached']} / 4",52,INK,'数')
    word(im,77,1144,'补到的扫描可以解除等候；同戳副本不会多算一次。',49,INK,'粗')
    word(im,77,1234,'表内传输和计算次数按第 49 拍统计，巡检点为整次试验的结果。',33,LOW)
    return im
def scene(f):
    a,b,c=runs();sec=f/FPS
    if sec>=24.5:
        im=summary(None,(a,b,c));footer(im,f,N);return im
    # Timeline cut boundaries choose log entries; no interpolation of pose or clock numbers.
    if sec<3.3:
        r=a;n=1;k=47 if sec<1.65 else 48;now=r.later(k)
        if now is None:now=r.start-1
    elif sec<5.8:
        r=a;n=1;k=49
        now=(r.start if sec<3.70 else r.send_times[0] if sec<4.22 else r.cal_times[0] if sec<4.88 else r.done)
    elif sec<15.0:
        r=b;n=2;k=49
        if sec<11.5: now=lerp(r.start,r.offer[7]['time'],(sec-5.8)/5.65)
        elif sec<12.6:now=r.offer[7]['time']
        elif sec<13.10:now=r.send_times[0]
        elif sec<13.8:now=max(r.send_times[1],r.cal_times[0]) if r.cal_times else r.send_times[1]
        else:now=r.done
    elif sec<16.15:
        r=b;n=2;k=50;now=r.later(50) or r.done
    elif sec<19.0:
        r=b;n=2;k=lerp(50,max(b.idx), (sec-16.15)/2.65);now=r.later(k)
    else:
        r=c;n=3;k=49
        now=lerp(c.start,c.done,(sec-19.0)/4.1)
    if k==49:
        # Select the latest actually recorded event no later than the editorial playhead.
        now=r.event_times[bisect.bisect_right(r.event_times,now)-1]
    row=r.idx[k];im=background().copy()
    if n==1:title='先看一次正常发送';desc='里程计和扫描带着同一时标，导航器收到一对才计算。'
    elif n==2:title='第三拍，迟到了';desc='里程计仍可发送。激光扫描先扣住，再补回同一拍。'
    else:title='如果那一拍一直不来';desc='另一次试验：从第 49 拍起，不再发送激光扫描。'
    top(im,n,title,desc,r.name)
    if sec>=16.15 and n==2:fullmap(im,floorplan(),r.tr,row,r.metrics['inspections'])
    else:mapdraw(im,r.tr,row,n)
    # Flashing state is based only on recorded message/command events.
    idx=until(r.offer_times,now)-1 if k>=49 else -1
    sent=until(r.send_times,now) if k>=49 else 0
    cal=until(r.cal_times,now) if k>=49 else 0
    apply=until(r.apply_times,now) if k>=49 else 0
    count=r.clear_seen(now) if k==49 else int(row['clear_count'])
    if k<49:held=f'已确认第 {k} 拍';caption=f'前方净空：第 {count} 拍';main=f'已确认 {count} 拍净空。';detail='车辆在原地等待第三拍。'
    elif sec>=16.15 and n==2:
        held=f'第 {k} 拍';caption='按仿真时标快放实际全程'
        main='扫描补到后，继续巡检。';detail='这段轨迹快放到终点；墙钟仍是同一组试验中的实录。'
    elif k==50:held='配对后进入下一拍';caption=f"车心 y = {float(row['y']):.3f} m";main='下一拍，车心才向前移动。';detail=f"从 {float(r.idx[49]['y']):.3f} m 移到 {float(row['y']):.3f} m；不是等待期间在滑行。"
    elif apply:
        held='第 49 拍配对完成';caption=f"本拍速度指令：{float(r.idx[49]['v']):.2f} m/s"
        main='第 49 拍只执行一次。';detail=f"扫描已发 {sent} 份，导航器对这个时标计算 {cal} 次。"
    elif n==3 and now>=r.done:
        held='第 49 拍超时结束';caption='最后有效反馈：第 48 拍';main='没有第三次净空确认，小车未起步。'
        detail=f"本次试验到点 {r.metrics['waypoints_reached']}/4。重发里程计不能替代缺失的扫描。"
    elif sent:
        held='等待同拍的速度与状态';caption=f'本拍已发扫描：{sent} 份'
        main=('副本带着同一个时标。' if sent>1 else '第九次机会，扫描终于发出。') if n==2 else ('导航器算出本拍指令。' if cal else '扫描已经发出。')
        detail=f"导航器对第 49 拍已计算 {cal} 次；世界记录到的配对执行 {apply} 次。"
    else:
        held='世界停在第 49 拍';caption='上一次确认：2 拍净空'
        main='墙钟在走，小车还在原处。';detail='未收到这一拍的扫描，前两拍不够起步。'
    elapsed=r.ms(now) if k>=49 and now is not None else None
    clocks(im,float(row['t']),elapsed,held,caption)
    labels(im,'传输记录   /   第 49 拍',main,detail)
    shown=[dict(e,sent=e['attempt'] in r.pub_by_offer and r.pub_by_offer[e['attempt']]<=now) for e in r.offer]
    attempts(im,shown,idx,'第 49 拍的发送机会 · 最近十次','横杠：未发扫描     对勾：本次机会发送扫描')
    footer(im,f,N)
    return im
def encode(path):
    args=['ffmpeg',*PROG,'-y','-f','rawvideo','-pixel_format','rgb24','-video_size',f'{W}x{H}','-framerate',str(FPS),'-i','pipe:0',*CODEC,str(path)]
    p=subprocess.Popen(args,stdin=subprocess.PIPE)
    try:
        for f in range(N):p.stdin.write(scene(f).tobytes())
    finally:p.stdin.close()
    if p.wait()!=0:raise RuntimeError('编码失败')
def check(path):
    obj=json.loads(subprocess.check_output(['ffprobe','-v','error','-count_frames','-show_streams','-of','json',str(path)]))
    assert len(obj['streams'])==1
    s=obj['streams'][0];assert (s['codec_name'],s['width'],s['height'],s['r_frame_rate'],int(s['nb_read_frames']))==('h264',W,H,'20/1',N)
def preview(mp4,path):
    # Whole film, downscaled only for the repository's clickable preview.
    subprocess.run(['ffmpeg',*PROG,'-y','-i',str(mp4),'-vf','fps=4,scale=768:432:flags=lanczos','-an','-c:v','libwebp_anim','-quality','68','-compression_level','4','-threads','2','-loop','0',str(path)],check=True)
def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('输出',type=Path,help='新建独立工作目录，不写回随库原片');p.add_argument('--三帧',action='store_true');p.add_argument('--逐帧',type=int,nargs='+',help='0 起计的实际影片帧号')
    a=p.parse_args();key,facts=fingerprint();out=a.输出.resolve()/key
    if HERE==a.输出.resolve() or HERE in a.输出.resolve().parents:p.error('请在影片源目录外重放')
    out.mkdir(parents=True,exist_ok=True)
    (out/'输入指纹.json').write_text(json.dumps({'指纹':key,**facts},ensure_ascii=False,indent=2)+'\n',encoding='utf8')
    if a.三帧 or a.逐帧 is not None:
        frames=a.逐帧 if a.逐帧 is not None else [57,239,473]
        for f in frames:
            if not 0<=f<N:p.error(f'帧号不在 0 至 {N-1} 范围内')
            scene(f).save(out/f'{f:04}.png')
    else:
        dst=out/MOVIE;tmp=out/'待核验.mp4';encode(tmp);check(tmp);os.replace(tmp,dst);preview(dst,out/PREVIEW)
    print(out)
if __name__=='__main__':main()
