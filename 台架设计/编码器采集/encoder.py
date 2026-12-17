# 两个输入位同时变化代表跳过了状态；只记错误，不补猜方向。
STEP = (0,1,-1,0, -1,0,0,1, 1,0,0,-1, 0,-1,1,0)
class Counter:
    def __init__(self, initial=0):
        self.last = initial
        self.count = self.invalid = 0
    def feed(self, now):
        before = self.last
        if before ^ now == 3:
            self.invalid += 1
        self.count += STEP[(before << 2) | now]
        self.last = now
