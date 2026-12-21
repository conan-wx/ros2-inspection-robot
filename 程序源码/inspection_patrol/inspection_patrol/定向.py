"""检查点定向：角度用弧度，时间用同拍里程计的纳秒戳。"""
import math
import csv

RADIUS = 0.095
TOL = math.radians(5)
TICK = 100_000_000
DWELL = 800_000_000
TIMEOUT = 8_000_000_000

def error(goal, yaw):
    return math.atan2(math.sin(goal-yaw), math.cos(goal-yaw))

class HeadingGate:
    def __init__(self):
        self.reset()

    def reset(self):
        self.enter = self.since = self.last = None
        self.duration = 0.0
        self.response = ("tracking", 0.0)

    def observe(self, stamp, inside, delta):
        if self.last is not None and stamp <= self.last:
            return self.response if stamp == self.last else ("stale", 0.0)
        prev, self.last = self.last, stamp
        if not inside:
            self.enter = self.since = None
            self.duration = 0.0
            self.response = ("tracking", 0.0)
            return self.response
        if self.enter is None:
            self.enter = stamp
        if abs(delta) <= TOL + 1e-12:
            if self.since is None or prev is None or stamp-prev != TICK:
                self.since = stamp
            self.duration = (stamp-self.since)*1e-9
            if stamp-self.since >= DWELL:
                self.response = ("signed", 0.0)
            else:
                self.response = ("inspect_heading", 0.0)
        else:
            self.since = None
            self.duration = 0.0
            self.response = ("align", max(-1.35,min(1.35,2.7*delta)))
        if self.response[0] != "signed" and stamp-self.enter >= TIMEOUT:
            self.response = ("alignment_timeout", 0.0)
        return self.response

COLUMNS=("t","waypoint","x","y","yaw","target_x","target_y","target_deg","error_deg",
         "position_error_m","qualified_s","signed","cmd_v","cmd_w","applied_v","applied_w","state")

def applied_turn(lock, wp, pose, goal, w):
    return 0.0 if lock and wp == 1 and math.dist(pose[:2],goal) <= RADIUS else w

def frame(t,wp,pose,scene,qualified,signed,v,w,actual_v,actual_w,state):
    gx,gy=scene["waypoints"][wp-1]
    target=scene["inspection_headings_deg"][wp-1]
    # 记录足够的小数，让读者独立复算每站到位、转向和停留条件。
    return [round(t,3),wp,*[round(z,10) for z in pose],gx,gy,target,
            round(math.degrees(error(math.radians(target),pose[2])),8),
            round(math.hypot(pose[0]-gx,pose[1]-gy),9),qualified,int(signed),
            *[round(z,9) for z in (v,w,actual_v,actual_w)],state]

def save(path,rows):
    with path.open("w",encoding="utf8",newline="") as f:
        writer=csv.writer(f,lineterminator="\n")
        writer.writerow(COLUMNS)
        writer.writerows(rows)
