"""在已保存的 .blend 内逐帧检查车、3 个信号槽与两个表针。"""
import bpy,sys,json,math
from pathlib import Path
h=Path(__file__).resolve().parent;sys.path.insert(0,str(h))
from 数据时轴 import sample,N,fingerprints,packet,HOLD,DROP
s=bpy.context.scene;assert json.loads(s['输入指纹'])==fingerprints();assert (s.frame_end,s.render.resolution_x,s.render.resolution_y,s.render.resolution_percentage)==(N,2560,1440,100)
bot=bpy.data.objects['车体 / 仿真记录的位移局部放大模型'];lamps=[bpy.data.objects[f'配对 {k} / 信号入槽'] for k in [47,48,49]];sim=bpy.data.objects['仿真钟指针'];wall=bpy.data.objects['等待墙钟指针']
err=0.;angular=0.
for f in range(1,N+1):
    q=sample(f);s.frame_set(f)
    err=max(err,abs(bot.location.x-(-1.31+3.4*(q['y']-2.05))),abs(bot.location.y-(.40-3.4*(q['x']-3))))
    assert q['seen']==[a.scale.x>.9 for a in lamps]
    angular=max(angular,abs(sim.rotation_euler.z+2*math.pi*(q['sim']-4.9)),abs(wall.rotation_euler.z+2*math.pi*q['wait']))
assert err<2e-6 and angular<1e-5
p=packet(HOLD);assert p['ctr'][49]['wall_ns']<p['applied'][49]['wall_ns']
assert p['mark'][48]<p['start']<=p['release'] and packet(DROP)['timeout']>packet(DROP)['start']
print(f'{N} 帧：车体位置最大差 {err:.3g} 场景单位，表针最大差 {angular:.3g} 弧度；信号槽位与导航步号逐帧相同。')
