"""从本版实验 CSV 取样。影片中的状态、计数和命令始终为当前行；不在两行间制造净空观测。"""
from pathlib import Path
import csv,json,math,bisect,hashlib
from functools import lru_cache
HERE=Path(__file__).resolve().parent
REPO=HERE.parents[1]
DATA=REPO/'试验结果'/'行人折返'/'ROS双节点'
MAP=REPO/'程序源码'/'inspection_patrol'/'inspection_patrol'/'junction.json'
NCASE,SAME,STAY='短暂折返','直接离开','持续占道'
OLD,NEW='一帧','三帧'
def digest(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
@lru_cache
def log(case,rule):
    f=DATA/case/rule/'轨迹.csv'
    with f.open(encoding='utf-8-sig') as fp:rows=list(csv.DictReader(fp))
    for q in rows:
        for k in ['t','x','y','yaw','v','w','obstacle_x','obstacle_y','clearance']:q[k]=float(q[k])
        for k in ['clear_count','waypoint']:q[k]=int(float(q[k]))
        q['corridor_hit']=str(q['corridor_hit']).strip().lower() in ('true','1','1.0','yes')
    times=[q['t'] for q in rows]
    assert len(times)>10 and all(abs(b-a-.1)<1e-5 for a,b in zip(times,times[1:]))
    return rows,times
@lru_cache
def events():
    rows,_=log(NCASE,NEW)
    # 找到等待期内被占位打断、随后连续净空并解除的一段。
    first=next(i for i,r in enumerate(rows) if r['corridor_hit'] and r['state']=='yield')
    bonus=next(i for i in range(first+1,len(rows)-1) if not rows[i]['corridor_hit'] and rows[i-1]['corridor_hit'])
    back=next(i for i in range(bonus+1,len(rows)-1) if rows[i]['corridor_hit'])
    open2=next(i for i in range(back+1,len(rows)-1) if not rows[i]['corridor_hit'])
    go=next(i for i in range(open2,len(rows)) if rows[i]['v']>0.001 or abs(rows[i]['w'])>.001)
    return {k:rows[i]['t'] for k,i in [('stop',first),('clear',bonus),('back',back),('reopen',open2),('go',go)]}
def lerp(t,pts):
    if t<=pts[0][0]:return pts[0][1]
    for (a,x),(b,y) in zip(pts,pts[1:]):
        if t<=b:return x+(y-x)*(t-a)/(b-a)
    return pts[-1][1]
def frame_t(s,film):
    ev=events(); stop,cle,back,reopen,go=[ev[k] for k in ('stop','clear','back','reopen','go')]
    if film:
        if s<14.0:
            pts=[(0,0),(2,stop),(4.8,max(stop,cle-.18)),(6.6,cle+.01),(8.7,back+.025),(10,max(back+.026,reopen-.01)),(12.7,go+.025),(13.98,go+1.0)]
            return NCASE,lerp(s,pts),0 if s<4.8 else (1 if s<9.6 else 2)
        b=log(STAY,NEW)[1]; begin=next(q['t'] for q in log(STAY,NEW)[0] if q['state']=='yield')
        return STAY,lerp(s,[(14,begin),(16.8,b[-1]),(18,b[-1])]),3
    if s<17.0:
        return NCASE,lerp(s,[(0,0),(2.8,stop),(5.2,max(stop,cle-.12)),(7.3,cle+.015),(9.8,back+.03),(11.5,reopen),(14.4,go+.015),(16.98,go+1.6)]),0
    if s<20.5:
        rows,times=log(SAME,NEW);g=next(i for i,q in enumerate(rows) if i>1 and q['v']>0 and rows[i-1]['state']=='yield')
        return SAME,lerp(s,[(17,rows[max(0,g-5)]['t']),(19,rows[g]['t']),(20.4,rows[min(len(rows)-1,g+8)]['t'])]),1
    times=log(STAY,NEW)[1]
    return STAY,lerp(s,[(20.5,0),(22.4,times[-1]),(23.99,times[-1])]),2
def sample(case,rule,t):
    rows,ts=log(case,rule);j=max(0,bisect.bisect_right(ts,t+1e-7)-1);return rows[j],j
def pose(case,rule,t):
    q,j=sample(case,rule,t);rows,ts=log(case,rule);r=rows[min(j+1,len(rows)-1)];a=max(0,min(1,(t-q['t'])/.1))
    def mix(k):return q[k]+(r[k]-q[k])*a
    dy=(r['yaw']-q['yaw']+math.pi)%(2*math.pi)-math.pi
    return mix('x'),mix('y'),q['yaw']+dy*a,mix('obstacle_x'),mix('obstacle_y')
