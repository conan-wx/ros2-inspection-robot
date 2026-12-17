"""从轨迹独立核对净空、里程与停车动作；不调用规划器或仿真引擎。

在仓库根目录运行：python3 自动测试/核对巡检轨迹.py
另一个检出目录可作为第一个参数。状态和速度均取自该次离散采样。
采样间下界使用圆盘距离的 Lipschitz 性：离端点最近的时刻不超过半个周期。
底盘按每周期恒定线速度和角速度积分，移动障碍按场景分段直线匀速运动；
场景转折点落在采样时刻。此下界不适用于未知障碍、实机轨迹或其他运动模型。
"""
from pathlib import Path
from math import hypot
import csv, json, sys
repo=Path(sys.argv[1]) if len(sys.argv)>1 else Path(__file__).resolve().parents[1]; s=json.loads(next(repo.glob("程序源码/*/*/scene.json")).read_text())
samples=sorted((repo/'试验结果').glob('*/轨迹.csv'))
assert samples, '未找到轨迹.csv'
for p in samples:
 meta=json.loads((p.parent/'指标.json').read_text()); data=list(csv.DictReader(p.open())); value=lambda row,key:float(row[key])
 if not data and meta['status']=='feedback_timeout':
  assert meta['steps']==0 and meta['distance_m']==0 and meta['waypoints_reached']==0; continue
 def gap(x,y,ox,oy):
  l,b,r,t=s['bounds']; solids=[x-l,r-x,y-b,t-y]
  for l,b,r,t in s['shelves']: solids+=[hypot(max(l-x,0,x-r),max(b-y,0,y-t))]
  return min(*solids,hypot(x-ox,y-oy)-s['moving_radius'])-s['robot_radius']
 pts=[tuple(value(row,i) for i in ('t','x','y','obstacle_x','obstacle_y')) for row in data]
 isolated=min(gap(*c[1:]) for c in pts)
 continuous_lower_bound=float('inf'); stops=sum(row['state']=='yield' or row['state']=='blocked' for row in data)
 for i,(p1,p2) in enumerate(zip(pts,pts[1:])):
  assert abs((p2[0]-p1[0])-meta['sample_dt_s']) <1e-8
  # 用本时间步的车身弧长及障碍位移，估计离最近采样时刻的最大相对位移。
  translating=abs(float(data[i]['v']))*(p2[0]-p1[0]); hazard_moving=hypot(p1[3]-p2[3],p1[4]-p2[4])
  continuous_lower_bound=min(continuous_lower_bound,min(gap(*p1[1:]),gap(*p2[1:]))-0.5*(translating+hazard_moving))
 last=data[-1]; assert float(last['v'])==float(last['w'])==0; assert last['state']==meta['status']
 assert abs(isolated-meta['min_clearance_m'])<=1e-5;assert continuous_lower_bound>0
 assert abs(meta['distance_m']-sum(hypot(x[1]-y[1],x[2]-y[2]) for x,y in zip(pts,pts[1:])))<1e-4
 assert len(meta['inspections'])==meta['waypoints_reached']
 for info in meta['inspections']:
  t=info['time_s']; r=min(data,key=lambda row:abs(value(row,'t')-t)); wx,wy=s['waypoints'][info['id']-1]
  assert abs(hypot(value(r,'x')-wx,value(r,'y')-wy)-info['position_error_m'])<.0001
 assert all(float(row['v'])==0 and float(row['w'])==0 for row in data if row['state'] in {'inspect','yield','blocked','complete'})
 print(meta['case'],len(pts),'terminal:',last['state'],'clearance sampled',round(isolated,6),'between-sample lower bound',round(continuous_lower_bound,6),'m')
