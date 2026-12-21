"""每个画面指向首站的一条真实 ROS 2 仿真记录；不把指令当作位姿。"""
from pathlib import Path
import csv,hashlib,math,json
from functools import lru_cache
HERE=Path(__file__).resolve().parent;ROOT=HERE.parents[2]
DATA=ROOT/'试验结果'/'定向签收'/'ROS双节点'
GROUP=('仅到位','到位并对准','首点转向卡住'); N=288;FPS=16;SCALE=2.7
def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def hashes():return {str(p.relative_to(ROOT)):digest(p) for name in GROUP for p in (DATA/name/'航向.csv',DATA/name/'指标.json')}
@lru_cache(None)
def rows(name):
    with (DATA/name/'航向.csv').open(encoding='utf-8-sig',newline='') as f:
        arr=[{k:(v if k=='state' else float(v) if v else None) for k,v in r.items()} for r in csv.DictReader(f)]
    selected=[r for r in arr if r['waypoint']==1]
    assert selected and all(abs(b['t']-a['t']-.1)<1e-6 for a,b in zip(selected,selected[1:]))
    return selected
@lru_cache(None)
def at(name):
    a=rows(name);inside=next(j for j,r in enumerate(a) if r['position_error_m']<=.095)
    first=next((j for j,r in enumerate(a) if j>=inside and abs(r['error_deg'])<=5),None)
    sign=next((j for j,r in enumerate(a) if r['signed']),None)
    return inside,first,sign
def sample(k):
    assert 1<=k<=N
    part=(k>64)+(k>144)+(k>208);begin=(1,65,145,209)[part];end=(64,144,208,288)[part]
    name=(GROUP[0],GROUP[1],GROUP[1],GROUP[2])[part];a=rows(name);enter,first,sign=at(name);u=(k-begin)/(end-begin)
    if part==0:left,right=max(0,enter-5),sign
    if part==1:left,right=enter,first
    if part==2:left,right=first,sign
    if part==3:left,right=enter,len(a)-1
    assert left is not None and right is not None and right>=left
    # 各段末尾留出定格，帧内数字仍来自被定格的同一行。
    z=min(1,max(0,u/.85));r=a[round(left+(right-left)*z)].copy()
    ang=math.radians(r['target_deg']);dx=r['x']-r['target_x'];dy=r['y']-r['target_y']
    inside=r['position_error_m']<=.095
    n=0 if (name==GROUP[0] or not inside or abs(r['error_deg'])>5 or r['qualified_s'] is None) else min(9,1+round(r['qualified_s']*10))
    r.update(part=part,u=u,lx=SCALE*(dx*math.cos(ang)+dy*math.sin(ang)),ly=SCALE*(-dx*math.sin(ang)+dy*math.cos(ang)),
             rz=math.atan2(math.sin(r['yaw']-ang),math.cos(r['yaw']-ang)),count=n,name=name,inside=inside)
    return r
