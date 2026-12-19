from PIL import Image,ImageDraw,ImageFont
from functools import lru_cache
from pathlib import Path
import subprocess,sys
def fontbase(name):
    return {'中':'/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc','粗':'/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc','衬':'/usr/share/fonts/opentype/noto/NotoSerifCJK-Bold.ttc','数':'/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf'}[name]
@lru_cache(None)
def font(size,name):return ImageFont.truetype(fontbase(name),size,index=2 if name!='数' else 0)
@lru_cache(2000)
def glyph(txt,size,fill,face):
    f=font(size,face);box=f.getbbox(txt,anchor='lt')
    im=Image.new('RGBA',(max(1,box[2]+3),max(1,box[3]+3)))
    ImageDraw.Draw(im).text((0,0),txt,anchor='lt',font=f,fill=fill)
    return im
def txt(im,x,y,s,z=32,c='#f5f2e9',f='中'):
    g=glyph(str(s),z,c,f);im.paste(g,(int(x),int(y)),g)
def encode(draw,count,fps,out):
    args=['ffmpeg','-hide_banner','-loglevel','error','-y','-f','rawvideo','-vcodec','rawvideo','-pix_fmt','rgb24','-s','2560x1440','-r',str(fps),'-i','-','-an','-c:v','libx264','-preset','veryfast','-threads','3','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(out)]
    p=subprocess.Popen(args,stdin=subprocess.PIPE)
    try:
        for j in range(1,count+1):p.stdin.write(draw(j).convert('RGB').tobytes())
    finally:p.stdin.close()
    if p.wait():raise RuntimeError('视频编码未完成')
