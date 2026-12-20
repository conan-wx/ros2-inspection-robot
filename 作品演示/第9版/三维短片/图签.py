"""诊断台的图签：读数取已有事件，不以墙钟间隔虚构里程或第三份新扫描。"""
from pathlib import Path
import sys,os,math,subprocess,json
from functools import lru_cache
from PIL import Image,ImageDraw,ImageFont
from 数据时轴 import sample,packet,FPS,N,HOLD,DROP
A='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc';B='/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc';S='/usr/share/fonts/opentype/noto/NotoSerifCJK-Bold.ttc';M='/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf'
@lru_cache(None)
def font(code,sz):return ImageFont.truetype({'a':A,'b':B,'s':S,'m':M}[code],sz,index=2 if code!='m' else 0)
def add(img,k):
    q=sample(k);p=q['part'];im=img.convert('RGBA');over=Image.new('RGBA',im.size);d=ImageDraw.Draw(over);bg=(18,35,36);iv=(241,236,211);pale=(188,210,200);mint=(155,228,183);amber=(255,179,98)
    # 上角署名留给几何主体；读取表盘不必在近景里来回寻字。
    d.rounded_rectangle((45,38,1180,157),radius=9,fill=(*bg,238))
    d.rectangle((49,58,55,138),fill=amber)
    def txt(x,y,t,fo,sz,col):d.text((x,y),t,font=font(fo,sz),fill=col,anchor='lm')
    tag=['01   车停在刻线旁','02   第三拍迟到了','03   同一拍只算一次','04   换一组：扫描不再到'][p]
    txt(78,79,'巡检车  /  锁步试验', 'a',31,pale)
    txt(81,119,tag,'b',39,iv)
    d.rounded_rectangle((2008,45,2509,112),radius=6,fill=(*bg,237));txt(2031,76,'双节点记录  ·  三维示意','a',34,pale)
    y=1222;d.rectangle((0,y,2560,1440),fill=(16,33,34,250));d.rectangle((0,y,2560,y+3),fill=(*pale,140));txt(76,1271,'仿真时刻', 'a',30,pale);txt(76,1340,f"{q['sim']:.1f} s",'m',67,mint)
    txt(442,1271,'从本组第 49 拍首个发布机会计时','a',30,pale)
    val='尚未开始' if q['step']<49 else f"{q['wait']*1000:,.1f} ms"
    txt(442,1340,val,'b' if q['step']<49 else 'm',56,amber)
    d.line((1076,1255,1076,1392), fill=(70,92,87),width=2)
    if p==0:
        title='车轮没转，系统还在等什么？'
        sub='每个亮起的槽位，代表导航器算过一次对应步号。'
    elif p==1:
        title='墙钟在走，仿真留在 4.9 秒。'
        sub=f"第 49 拍：已有 {q['offers']} 次发送机会，到目前仍未发出扫描。"
    elif p==2:
        if not q['seen'][2]:
            title='第三拍，等到第九次机会。';sub='看右端的空槽：只有收到扫描并与里程配对，导航才会计算。'
        elif q['step']==49:
            title='两份同戳扫描，只亮一个槽。'
            sub='第 49 拍给出 0.06 米/秒；记录里这一拍的车心仍在 2.050 米。'
        else:
            title='从下一拍起，车心才动。'
            sub=f"仿真步号 {q['step']}  ·  车心纵坐标 {q['y']:.3f} 米；读数取自世界节点。"
    else:
        title='一直不来，车就停在这里。'
        sub=(f"本次墙钟等待 {q['wait']:.3f} 秒后超时；车心纵坐标仍为 {q['y']:.3f} 米。" if q['late'] else '独立试次：扫描一直缺失。前两格来自已收到的步号，不是新反馈。')
    txt(1120,1290,title,'s',53,iv);txt(1123,1361,sub,'a',35,pale)
    d.rectangle((0,1432,2560,1439),fill=(41,56,53));d.rectangle((0,1432,k*2560//N,1439),fill=(222,153,80))
    return Image.alpha_composite(im,over).convert('RGB')
def main():
    folder=Path(sys.argv[1]);out=Path(sys.argv[2]);out.parent.mkdir(exist_ok=True,parents=True)
    if len(sys.argv)>3 and sys.argv[3]=='--取帧':
        out.mkdir(exist_ok=True,parents=True)
        for ss in sys.argv[4:]:
            f=int(ss);im=Image.open(folder/f'{f:04d}.jpg');add(im,f).save(out/f'图签{f}.jpg',quality=94)
        return
    p=subprocess.Popen(['ffmpeg','-v','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s','2560x1440','-r',str(FPS),'-i','-','-an','-c:v','libx264','-threads','3','-preset','medium','-crf','19','-pix_fmt','yuv420p','-movflags','+faststart',str(out)],stdin=subprocess.PIPE)
    try:
        for f in range(1,N+1):p.stdin.write(add(Image.open(folder/f'{f:04d}.jpg'),f).tobytes())
    finally:p.stdin.close()
    if p.wait():raise SystemExit('ffmpeg 编码失败')
if __name__=='__main__':main()
