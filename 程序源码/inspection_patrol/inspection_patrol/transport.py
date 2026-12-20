"""锁步传感器试验：只按同一仿真拍的发布机会暂扣，不读取导航状态。"""
import csv
from pathlib import Path
import time


class ScanOffers:
    def __init__(self, step=-1, hold=0, extra=False):
        if step < -1 or hold < 0 or (step == -1 and (hold or extra)):
            raise ValueError("暂扣/重复的目标拍必须存在，暂扣次数不得为负")
        self.step, self.hold, self.extra = step, hold, extra
        self.last = None
        self.count = 0

    def offer(self, step, drop_after=-1):
        if step != self.last:
            self.last, self.count = step, 0
        self.count += 1
        if drop_after >= 0 and step >= drop_after:
            return self.count, 0, "permanent"
        if step == self.step:
            if self.count <= self.hold:
                return self.count, 0, "held"
            if self.extra and self.count == self.hold + 1:
                return self.count, 2, "release_duplicate"
        return self.count, 1, "sent"


FIELDS = ("event","wall_ns","wall_elapsed_ms","step","stamp_ns","offer","detail","x","y","yaw",
          "cmd_match","status_match","last_clear_count","paired_clear_count","last_paired_step","v","w")


class Trace:
    def __init__(self, folder, name):
        folder = Path(folder)
        folder.mkdir(parents=True, exist_ok=True)
        self.f = (folder/name).open("x", newline="", encoding="utf8")
        self.csv = csv.DictWriter(self.f, FIELDS, lineterminator="\n")
        self.csv.writeheader()
        self.origin = time.monotonic_ns()

    def add(self, event, step, stamp_ns, **values):
        now = time.monotonic_ns()
        self.csv.writerow(dict(event=event, step=step, stamp_ns=stamp_ns, wall_ns=now,
                               wall_elapsed_ms=round((now-self.origin)/1e6, 4), **values))
        self.f.flush()

    def close(self):
        if not self.f.closed:
            self.f.close()
