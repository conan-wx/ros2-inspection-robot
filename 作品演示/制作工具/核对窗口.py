#!/usr/bin/env python3
"""实际 QWidget 四个时刻的截图，与录像器使用的原始图像逐字节比较。"""
import sys,os,hashlib
sys.dont_write_bytecode=True
os.environ.setdefault('QT_QPA_PLATFORM','offscreen')
from 巡检回放 import W,G,load,SC,TR,Viewer
def digest(im):
    im=im.convertToFormat(G.QImage.Format_RGB32);p=im.constBits();p.setsize(im.sizeInBytes())
    return hashlib.sha256(p.asstring(im.sizeInBytes())).hexdigest()
app=W.QApplication([]);scene,rows=load(SC,TR);v=Viewer(scene,rows,2);v.resize(2560,1440);v.show();app.processEvents()
for t in [0,2.5,14.3,52.7]:
    v.t=t;v.repaint();app.processEvents()
    shown=v.grab().toImage();raw=G.QImage(2560,1440,G.QImage.Format_RGB32);p=G.QPainter(raw);v.draw(p,t);p.end()
    assert digest(shown)==digest(raw),f'{t} 秒：窗口与编码前的帧不同'
    print(f'{t:g} 秒：窗口与编码前的帧相同')
