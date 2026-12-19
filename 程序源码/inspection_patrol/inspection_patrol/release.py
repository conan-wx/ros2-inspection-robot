"""停车走廊重新开放后的起步确认；所有输入均来自导航侧。"""
import math

class ClearToGo:
    """一次完整让行只开一个 12 s 的等待窗口；只用仿真采样时标，不用墙钟。"""
    def __init__(self, frames):
        if type(frames) is not int or frames not in (1,3):
            raise ValueError("起步确认帧数只能是 1 或 3")
        self.frames = frames
        self.since = self.latest = None
        self.count = 0
        self.decision = "track"
        self.events = []

    def observe(self, t, blocked, valid, dt):
        if not math.isfinite(t) or not math.isfinite(dt) or dt <= 0:
            raise ValueError("采样时刻须有限且周期必须为正")
        last = self.latest
        if last is not None and t <= last:
            if self.since is None:
                self.since = last
                self.events.append({"event":"stop","time_s":round(last,3)})
            self.count = 0
            self.decision = "old_stamp"
            return True
        contiguous = last is not None and abs((t-last)-dt) <= 1e-6
        self.latest = t
        if self.since is None:
            self.count = 0
            if not blocked and valid:
                self.decision = "track"
                return False
            self.since = t
            self.events.append({"event":"stop","time_s":round(t,3)})
        # 与原策略一致：初次停车拍计入 120 拍。短暂净空不能重开等待窗口。
        if t-self.since+dt >= 12.-1e-7:
            self.count = 0
            self.decision = "expired"
            self.events.append({"event":"timeout","time_s":round(t,3)})
            return True
        if not valid or blocked:
            self.count = 0
            self.decision = "occupied" if valid else "invalid"
            return True
        self.count = (self.count if contiguous else 0)+1
        self.decision = "confirm"
        if self.count < self.frames:
            return True
        self.since = None
        self.decision = "released"
        self.events.append({"event":"restart","time_s":round(t,3)})
        return False
