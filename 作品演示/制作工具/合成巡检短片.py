#!/usr/bin/env python3
"""给 2560×1440 Blender 帧加入来自同一次试验的文字标注。"""
import argparse,bisect,csv,subprocess,math,time,json
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
P=argparse.ArgumentParser();P.add_argument('frames',type=Path,help='含 0001.jpg 至 0480.jpg 的目录');P.add_argument('video',type=Path);P.add_argument('--poster',type=Path);P.add_argument('--font',type=Path,default=Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'));P.add_argument('--bold-font',type=Path,default=Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'));P.add_argument('--frame',type=int,help='仅输出此帧至 --poster，用于校样');P.add_argument('--wait',action='store_true',help='与并行渲染同时运行时，等候每帧写完');a=P.parse_args()
root=Path(__file__).resolve().parents[2];rows=list(csv.DictReader((root/'试验结果/巡检/轨迹.csv').open()));ts=[float(r['t']) for r in rows]
arrivals=[float(e['time_s']) for e in json.loads((root/'试验结果/巡检/指标.json').read_text())['inspections']]
FO={};ink=(225,236,230);muted=(177,198,193);mint=(92,238,195);amber=(255,179,96)
def font(size,b=False):
    if (size,b) not in FO:FO[size,b]=ImageFont.truetype(str(a.bold_font if b else a.font),size,index=2)
    return FO[size,b]
def label(d,xy,text,size,col=ink,b=False,anchor='la'):d.text(xy,text,font=font(size,b),fill=col,anchor=anchor,stroke_width=0)
def draw(f):
    source=a.frames/f'{f:04d}.jpg'
    if a.wait:
        start=time.monotonic()
        while time.monotonic()-start<1800:
            try:
                with source.open('rb') as sourcefile:
                    sourcefile.seek(-2,2)
                    if sourcefile.read()==b'\xff\xd9':break
            except (FileNotFoundError,OSError):pass
            time.sleep(.5)
        else:raise TimeoutError(source)
    im=Image.open(source).convert('RGB');assert im.size==(2560,1440)
    d=ImageDraw.Draw(im,'RGBA');clk=(f-1)/20
    if f<=84:
        sec=clk*.21;num=1;head='差速巡检底盘';note='双轮驱动     /     轮距 300 mm     /     轮半径 65 mm'
    elif f<=186:
        sec=.55+(clk-4.2)*1.1;num=2;head='通道横穿';note='扫描线按当前位姿重算，图中仅画前方 11 束'
    elif f<=304:
        sec=6+(clk-9.3)*1.42;num=3;head='让行后继续巡检';note='从同一条位姿记录回放，不切换试验'
    else:
        sec=min(ts[-1],14.3+(clk-15.2)*(52.7-14.3)/8.75);num=4;head='四点巡检';note='线条只保留已行驶的部分'
    n=max(0,bisect.bisect_right(ts,sec+1e-7)-1);row=rows[n];state={'tracking':'行驶','yield':'让行','inspect':'检查','complete':'完成','blocked':'受阻'}[row['state']]
    # 整条影片不用全屏字卡；画面下沿用一条薄图签给出解释。
    d.rounded_rectangle((86,65,624,229),radius=14,fill=(14,29,33,220))
    d.rectangle((86,92,92,200),fill=mint)
    label(d,(126,90),f'{num:02d}    /    仓内巡检',29,muted)
    label(d,(124,133),head,55,ink,True)
    d.rounded_rectangle((84,1285,2476,1381),radius=11,fill=(14,29,33,225))
    label(d,(121,1303),note,35,ink);label(d,(2423,1302),f'{state}     /     仿真 {float(row["t"]):05.1f} 秒',36,mint if state!='让行' else amber,True,'ra')
    if num==4:
        # 四个检查点完成时刻，从同一试验指标读取。
        completed=bisect.bisect_right(arrivals,float(row['t'])+1e-7)
        d.rounded_rectangle((2075,68,2475,198),radius=12,fill=(14,29,33,225))
        label(d,(2111,85),'已完成检查点',26,muted);label(d,(2110,121),f'{completed}   /   4',42,mint,True)
    if a.poster and (a.frame==f or (not a.frame and f==44)):im.save(a.poster,quality=93,optimize=True)
    return im
if a.frame:
    assert a.poster; draw(a.frame)
else:
    cmd=['ffmpeg','-y','-v','error','-filter_threads','1','-filter_complex_threads','1','-f','rawvideo','-s','2560x1440','-r','20','-pix_fmt','rgb24','-i','-','-an','-c:v','libx264','-threads','2','-crf','20','-preset','fast','-x264-params','rc-lookahead=10:sync-lookahead=0','-pix_fmt','yuv420p','-movflags','+faststart',str(a.video)]
    p=subprocess.Popen(cmd,stdin=subprocess.PIPE)
    for f in range(1,481):p.stdin.write(draw(f).tobytes())
    p.stdin.close();assert p.wait()==0
