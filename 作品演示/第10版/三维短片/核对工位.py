"""检查可编辑场景的 288 个关键帧，与主导这些帧的原始观测逐一核对。"""
import bpy,sys,json,math
from pathlib import Path
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE))
from 观测时轴 import sample,hashes,N
s=bpy.context.scene;d=bpy.data.objects;assert json.loads(s['输入指纹'])==hashes()
assert s.render.fps==16 and s.frame_end==288
worst=0
for f in range(1,N+1):
    q=sample(f);s.frame_set(f)
    p=d['车体 / 实际车心与航向'].location;a=d['车体 / 实际车心与航向'].rotation_euler.z;b=d['车头青针 / 对照目标橙区'].rotation_euler.z
    worst=max(worst,abs(p.x-q['lx']),abs(p.y-q['ly']),abs(a-q['rz']),abs(b-q['rz']))
    assert all((d['连续合格观测 %d'%(j+1)].scale.x>.5)==(j<q['count']) for j in range(9))
assert worst<1e-5,worst
print('全288帧：车心、车头、角尺青针、九个观测灯符合冻结数据；最大绝对差',worst)
