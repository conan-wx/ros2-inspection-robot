"""三份运行记录的共同读数；地图和证据的选择在 数据索引.json 固定。"""
import bisect,csv,json,math,os
from pathlib import Path
from functools import lru_cache
HERE=Path(__file__).resolve().parent
ROOT=Path(os.environ.get('PATROL_REPO',HERE.parents[2])).resolve()
def cases():
    return json.loads((HERE/'数据索引.json').read_text(encoding='utf-8'))
@lru_cache
def load(key):
    case=cases()[key];d=ROOT/case['dir']
    m=json.loads((d/'指标.json').read_text());sc=json.loads((ROOT/'程序源码/inspection_patrol/inspection_patrol'/f"{m['map']}.json").read_text())
    with (d/'轨迹.csv').open() as f:rows=list(csv.DictReader(f))
    for r in rows:
        for k in ('t','x','y','yaw','v','w','obstacle_x','obstacle_y','obstacle2_x','obstacle2_y'):
            if k in r:r[k]=float(r[k]) if r[k] else float('nan')
    assert len(rows)==m['steps'] and abs(rows[-1]['t']-m['duration_s'])<1e-6
    times=[r['t'] for r in rows]
    assert all(t<b for t,b in zip(times,times[1:]))
    return sc,m,rows,times
def sample(bundle,t):
    _,_,rs,ts=bundle;i=max(0,bisect.bisect_right(ts,t+1e-9)-1);a,b=rs[i],rs[min(len(rs)-1,i+1)]
    u=0 if a is b else max(0,min(1,(t-a['t'])/(b['t']-a['t'])))
    d=b['yaw']-a['yaw']
    return i,dict(a,x=a['x']+(b['x']-a['x'])*u,y=a['y']+(b['y']-a['y'])*u,yaw=a['yaw']+math.atan2(math.sin(d),math.cos(d))*u)
def obstacles(r):
    return [(r[k+'_x'],r[k+'_y']) for k in ('obstacle','obstacle2') if k+'_x' in r and math.isfinite(r[k+'_x']) and math.isfinite(r[k+'_y'])]
def done(m,t):
    return sum(i['time_s']<=t+1e-7 for i in m['inspections'])
def events(m,t):
    return [ev for ev in m['replans'] if ev['time_s']<=t+1e-7]
def lerp(a,b,f):return a+(b-a)*max(0,min(1,f))
def through(value,anchors):
    if value<=anchors[0][0]:return anchors[0][1]
    for (p,q),(r,s) in zip(anchors,anchors[1:]):
        if value<=r:return lerp(q,s,(value-p)/(r-p))
    return anchors[-1][1]
