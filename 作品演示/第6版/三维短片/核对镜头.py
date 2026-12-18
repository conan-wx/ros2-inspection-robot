"""在成片的可编辑场景上逐帧对照 CSV，另由 ffprobe 检查编码。"""
import json, math, sys
from pathlib import Path
import bpy
here=Path(__file__).resolve().parent
sys.path[:0]=[str(here),str(here.parent/"原生仿真")]
from 镜头时间 import timeline,FRAME_COUNT,FPS
from 回放数据 import load,sample,completed,CASES
scene=bpy.context.scene
assert (scene.render.resolution_x,scene.render.resolution_y,scene.render.resolution_percentage)==(2560,1440,100)
assert scene.frame_start==1 and scene.frame_end==FRAME_COUNT and scene.render.fps==FPS
bundles=[load(x) for x in CASES]
cols=[bpy.data.collections[name] for name in ("默认策略 / 转运区","开放绕行 / 转运区","开放绕行 / 窄口")]
max_pos=max_yaw=0
for f in range(1,FRAME_COUNT+1):
    shot,u,ix,t=timeline(f,bundles);sc,m,rows=bundles[ix];i,row=sample(bundles[ix],t)
    scene.frame_set(f);col=cols[ix]
    bot=next(o for o in col.objects if o.type=='EMPTY' and o.name.startswith("实际位姿"))
    max_pos=max(max_pos,math.hypot(bot.location.x-22*ix-row['x'],bot.location.y-row['y']))
    d=bot.rotation_euler.z-row["yaw"];max_yaw=max(max_yaw,abs(math.atan2(math.sin(d),math.cos(d))))
    ev=next(iter(m.get("replans",[])),None)
    for o in col.objects:
        if o.name.startswith("扫描形成的占据边界"):assert bool(o.hide_render)==(t+1e-7<ev["time_s"]),(f,o.name)
        if o.name.startswith("第 1 段重规划路线"):
            assert bool(o.hide_render)==(t+1e-7<ev["time_s"] or completed(m,t)>=1),(f,o.name)
    assert sum(not o.hide_render for o in col.objects if o.name.startswith("已到点"))==completed(m,t),(f,t)
assert max_pos<5e-6 and max_yaw<1e-5,(max_pos,max_yaw)
print(json.dumps({"frames_checked":FRAME_COUNT,"max_xy_error_m":max_pos,"max_yaw_error_rad":max_yaw,"visibility_checked":["waypoint","observed_box","first_leg_replan"]},ensure_ascii=False))
