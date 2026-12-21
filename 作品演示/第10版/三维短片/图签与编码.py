"""固定尺寸三维底图 + 来自同一采样行的图签；不画假轨迹，不补伪数据。"""
from pathlib import Path
import sys,subprocess
from functools import lru_cache
from PIL import Image,ImageDraw,ImageFont
from 观测时轴 import sample,FPS,N
FONTS={'正':'/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc','粗':'/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc','宋':'/usr/share/fonts/opentype/noto/NotoSerifCJK-Bold.ttc','数':'/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf'}
@lru_cache(None)
def font(name,size):return ImageFont.truetype(FONTS[name],size,index=0 if name=='数' else 2)
def add(im,k):
    im=im.convert('RGB');assert im.size==(2560,1440)
    d=ImageDraw.Draw(im);q=sample(k);j=q['part']
    navy=(16,36,49);ice=(149,228,230);white=(246,240,216);sub=(196,211,212);honey=(255,179,93);green=(152,219,155)
    def tx(x,y,t,kind,size,color):
        d.text((x,y),t,font=font(kind,size),fill=color,anchor='lm')
    # 不遮挡底部的航向和顶部时间尺。
    d.rounded_rectangle((56,44,832,171),radius=14,fill=navy);d.rectangle((59,62,67,151),fill=honey)
    tx(97,84,'工位 01     巡检机器人  /  定向签收','正',29,sub)
    tx(94,136,('01   仅检查位置','02   加上目标朝向','03   守住五度带','04   对照：转向卡住')[j],'粗',43,white)
    d.rectangle((0,1195,2560,1440),fill=navy);d.rectangle((0,1195,2560,1198),fill=(98,131,132))
    tx(70,1247,'仿真时刻','正',31,sub);tx(67,1326,f"{q['t']:.1f} s",'数',63,white)
    tx(426,1247,'车头离目标朝向','正',31,sub);tx(424,1326,f"{abs(q['error_deg']):.1f}°",'数',64,ice)
    d.line((860,1230,860,1388),fill=(83,113,120),width=2)
    if j==0:
        title='车到了，就算完成了吗？' if not q['signed'] else '第一点签收时，车头还差一个直角。'
        desc='青针指车头，橙区指目标。只按位置签收时，不检查这个角度。'
    elif j==1:
        title='位置不变，车头转向橙色刻线。' if not q['count'] else '车头刚进五度带，还不能签收。'
        desc=f"距点心 {q['position_error_m']*100:.1f} 厘米  ·  仿真执行角速度 {q['applied_w']:.2f} 弧度/秒。"
    elif j==2:
        title='每亮一格，代表一次合格观测。' if not q['signed'] else '九个时间戳跨过 0.8 秒，签收。'
        desc=f"架顶时间尺   {q['count']} / 9 格      连续合格 {q['qualified_s']:.1f} 秒      {'首点已签收' if q['signed'] else '首点尚未签收'}。"
    else:
        if q['state']=='alignment_timeout':
            title='超时退出，首点没有签收。';desc=f"入圈后执行角速度一直为零；超时这一拍，导航请求也回到零。"
        else:
            title='导航要求转，仿真底盘没有转。';desc=f"导航请求 {q['cmd_w']:.2f} 弧度/秒     仿真执行 {q['applied_w']:.2f} 弧度/秒     本组独立于上一镜。"
    tx(910,1262,title,'宋',53,white);tx(913,1342,desc,'正',35,sub)
    tx(70,1398,'ROS 2 仿真记录  ·  货架标和角尺为示意','正',23,sub)
    d.rectangle((0,1434,2560,1440),fill=(67,89,97));d.rectangle((0,1434,round(2560*k/N),1440),fill=honey)
    return im
def main():
    cache=Path(sys.argv[1]);out=Path(sys.argv[2])
    if len(sys.argv)>3:
        out.mkdir(parents=True,exist_ok=True)
        for s in sys.argv[3:]:
            k=int(s)
            with Image.open(cache/f'{k:04d}.jpg') as im:add(im,k).save(out/f'分镜{k:03d}.jpg',quality=95)
        return
    out.parent.mkdir(parents=True,exist_ok=True)
    # 始终从原幅图直接编码；有声轨、拉伸或由旧 MP4 转码均不在此入口。
    temp=out.with_name(out.stem+'.part.mp4')
    enc=subprocess.Popen(['ffmpeg','-v','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s','2560x1440','-r',str(FPS),'-i','pipe:0','-an','-c:v','libx264','-threads','3','-preset','veryfast','-crf','18','-maxrate','4550k','-bufsize','2700k','-pix_fmt','yuv420p','-movflags','+faststart',str(temp)],stdin=subprocess.PIPE)
    for k in range(1,N+1):
        with Image.open(cache/f'{k:04d}.jpg') as im:enc.stdin.write(add(im,k).tobytes())
    enc.stdin.close()
    if enc.wait():raise RuntimeError('FFmpeg 未正常完成')
    temp.replace(out)
if __name__=='__main__':main()
