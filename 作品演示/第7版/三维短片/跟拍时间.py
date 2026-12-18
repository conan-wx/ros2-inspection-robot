"""视频共 18 秒。前三段是同一场运行，末段切换到独立窄口试验。"""
from 轨迹读数 import load,through
FPS=15;COUNT=270
def frame_at(frame):
    s=(frame-1)/FPS
    if s>=14:
        key='gate'; m=load(key)[1];t=through(s,[(14,0),(15.2,m['replans'][0]['time_s']),(17.35,m['duration_s'])]);part=3
    else:
        key='two';m=load(key)[1];a,b=m['replans'][:2];first=m['inspections'][0]['time_s']
        t=through(s,[(0,0),(2.7,a['time_s']),(6.3,b['observation_start_s']),(8.5,b['time_s']),(13.8,first)])
        part=0 if t<a['time_s'] else (1 if t<b['time_s'] else 2)
    return key,t,part
