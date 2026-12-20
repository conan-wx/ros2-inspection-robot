"""把墙钟、步号和导航动作放上同一时轴。不填补缺失扫描，不把仿真秒当墙钟。"""
from pathlib import Path
import csv,hashlib,math,bisect
from functools import lru_cache
HERE=Path(__file__).resolve().parent;REPO=HERE.parents[2];BASE=REPO/'试验结果'/'第三拍迟到'
HOLD='暂扣后补到';DROP='永久缺测';FPS=16;N=288
def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def fingerprints():return {str(p.relative_to(REPO)):digest(p) for name in (HOLD,DROP) for f in ('传输.csv','导航.csv','轨迹.csv') for p in (BASE/name/f,)}
def read(path):
    with path.open(encoding='utf-8-sig') as h:return list(csv.DictReader(h))
@lru_cache(None)
def packet(name):
    w=read(BASE/name/'传输.csv');n=read(BASE/name/'导航.csv');tr=read(BASE/name/'轨迹.csv')
    for row in w+n:
        for k in ['wall_ns','step']:row[k]=int(row[k])
    offers=[r for r in w if r['event']=='offer' and r['step']==49];start=offers[0]['wall_ns']
    applied={r['step']:r for r in w if r['event']=='apply'}
    ctr={r['step']:r for r in n if r['event']=='controller_step'}
    mark={k:ctr[k]['wall_ns'] for k in [47,48]};assert ctr[47]['paired_clear_count']=='1' and ctr[48]['paired_clear_count']=='2'
    # world 记录包含时钟当前值；跳步到下一拍即首次观察到世界位移。
    pose=[r for r in w if r['event'] in ['offer','apply','timeout']];pt=[r['wall_ns'] for r in pose]
    tx=[r for r in w if r['event']=='scan_published' and r['step']==49]
    arr=[r for r in n if r['event']=='scan_arrival' and r['step']==49]
    if name==HOLD:
        assert len(tx)>=2 and any(r['detail']=='cached' for r in arr) and len([r for r in n if r['event']=='controller_step' and r['step']==49])==1
        assert abs(float(applied[49]['v'])-.06)<1e-6 and abs(float(applied[49]['y'])-2.05)<1e-6
        assert abs(float(applied[50]['y'])-2.056)<1e-6
        release=tx[0]['wall_ns'];timeout=None
        last=next(r for r in pose if r['step']==52 and r['event']=='offer')['wall_ns']
    else:
        assert not tx and 49 not in ctr and 49 not in applied
        release=None;timeout=next(r for r in pose if r['event']=='timeout')['wall_ns'];last=timeout
    return dict(w=w,ctr=ctr,applied=applied,mark=mark,offers=offers,start=start,pose=pose,pt=pt,tx=tx,arr=arr,release=release,timeout=timeout,last=last)
def linear(u,keys):
    if u<=keys[0][0]:return keys[0][1]
    for (a,x),(b,y) in zip(keys,keys[1:]):
        if u<=b:return round(x+(y-x)*((u-a)/(b-a)))
    return keys[-1][1]
def sample(k):
    sec=(k-1)/FPS;part=0 if sec<3.5 else 1 if sec<8 else 2 if sec<12.5 else 3
    begin=[0,3.5,8,12.5][part];finish=[3.5,8,12.5,18][part];u=(sec-begin)/(finish-begin)
    name=DROP if part==3 else HOLD;p=packet(name);start=p['start'];rel=p['release']
    if part==0:
        t=linear(u,[(0,p['mark'][47]-1000),(.24,p['mark'][47]+1000),(.65,p['mark'][48]+1000),(.93,start),(1,start)])
    elif part==1:
        t=linear(u,[(0,start),(.95,p['offers'][7]['wall_ns']),(1,rel-1)])
    elif part==2:
        arrival=p['ctr'][49]['wall_ns'];apply=p['applied'][49]['wall_ns']
        t=linear(u,[(0,rel-1),(.14,arrival),(.31,max(apply-1,arrival)),(.47,apply),(.65,p['applied'][50]['wall_ns']),(1,p['last'])])
    else:
        t=linear(u,[(0,start),(.78,p['timeout']),(1,p['timeout'])])
    i=max(0,bisect.bisect_right(p['pt'],t)-1);r=p['pose'][i]
    def count(data):return sum(d['wall_ns']<=t for d in data)
    seen=[(p['ctr'].get(i) is not None and p['ctr'][i]['wall_ns']<=t) for i in [47,48,49]]
    # 触点是这三个步号是否执行过，而不是“当前正在累计的净空数”。
    q=dict(part=part,u=u,t=t,case=name,step=r['step'],sim=r['step']*.1,wait=max(0,(t-start)*1e-9),x=float(r['x']),y=float(r['y']),yaw=float(r['yaw']),seen=seen,
       tx=count(p['tx']),offers=count(p['offers']),v49=(float(p['ctr'][49]['v']) if seen[2] else None),late=(p['timeout'] is not None and t>=p['timeout']),pulse=0.)
    if part==2 and q['tx']>0 and u<.49:q['pulse']=1+.65*max(0,math.sin(math.pi*u/.49))
    return q
