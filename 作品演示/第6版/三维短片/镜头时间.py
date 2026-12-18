"""四段独立的仿真时间到银幕时间映射；快放段单独注明。"""
FPS=15
FRAME_COUNT=300
EDGES=(0,4,8,15.5,20)
def timeline(f,bundles):
    a=(f-1)/FPS;s=0 if a<4 else 1 if a<8 else 2 if a<15.5 else 3
    u=(a-EDGES[s])/(EDGES[s+1]-EDGES[s]); ix=(0,1,1,2)[s]
    m=bundles[ix][1]; cap=m['duration_s']
    if s==0:t=cap*min(1,u*1.2)
    elif s==1:t=min(m["replans"][0]["time_s"]+.38,.7+u*4)
    elif s==2:
        begin=m["replans"][0]["time_s"];t=begin+(cap-begin)*min(1,u*1.10)
    else:t=cap*min(1,u*1.20)
    return s,u,ix,t
