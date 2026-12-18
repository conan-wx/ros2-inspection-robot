"""把 .blend 的车体、占道框和在用路径逐帧对回双节点轨迹与事件。"""
import bpy,math,sys,json
from pathlib import Path
d=Path(__file__).resolve().parent;sys.path[:0]=[str(d),str(d.parent/'原生仿真')]
from 轨迹读数 import load,sample,events,done
from 跟拍时间 import COUNT,FPS,frame_at
s=bpy.context.scene;assert (s.render.resolution_x,s.render.resolution_y,s.render.resolution_percentage,s.render.fps,s.frame_end)==(2560,1440,100,FPS,COUNT)
max_xy=max_yaw=0.; report=[]
for f in range(1,COUNT+1):
    k,t,part=frame_at(f);sc,m,rs,ts=load(k);idx,r=sample(load(k),t);s.frame_set(f);off=30 if k=='gate' else 0
    col=bpy.data.collections['岔口' if k=='two' else '窄口'];obj=next(z for z in col.objects if z.name.startswith('跟踪位姿') and z.type=='EMPTY')
    dx=obj.location.x-off-r['x'];dy=obj.location.y-r['y'];max_xy=max(max_xy,math.hypot(dx,dy))
    dyaw=obj.rotation_euler.z-r['yaw'];max_yaw=max(max_yaw,abs(math.atan2(math.sin(dyaw),math.cos(dyaw))))
    ev=events(m,t)
    boxes=[z for z in col.objects if z.name.startswith('扫描包围框')];assert sum(not z.hide_render for z in boxes)==4*len(ev),(f,t)
    curves=[z for z in col.objects if '条候选路线' in z.name and not z.hide_render]
    active=(ev and ev[-1]['result']=='found' and not done(m,t))
    assert len(curves)==int(bool(active)),(f,t)
    if active:
        assert curves[0].name.startswith(f'第{len(ev)}条候选路线')
        points=curves[0].data.splines[0].points;expect=ev[-1]['path_m'];assert len(points)==len(expect)
        assert all(math.hypot(a.co[0]-off-b[0],a.co[1]-b[1])<5e-6 for a,b in zip(points,expect))
    if f in (1,42,96,129,195,211,258,270):report.append(dict(frame=f,scenario=k,t=round(t,3),visible_boxes=len(ev),v=r['v']))
assert max_xy<5e-6 and max_yaw<5e-6,(max_xy,max_yaw)
print(json.dumps({'frames':COUNT,'position_error_m':max_xy,'yaw_error_rad':max_yaw,'samples':report},ensure_ascii=False))
