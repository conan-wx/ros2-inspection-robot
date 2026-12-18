"""短距激光点簇保守外推。输入仅有里程计、固定地图和 120 束量测。"""
import math


def observed_box(pose, ranges, angles, scene):
    """只取原停车走廊内、出现在已知地图射线命中之前的点。"""
    from .core import ray_box
    x, y, yaw = pose
    hits = []
    for a, r in zip(angles, ranges):
        if not (math.isfinite(r) and 0.0 < r * math.cos(a) < 0.72
                and abs(r * math.sin(a)) < 0.285):
            continue
        dx, dy = math.cos(yaw + a), math.sin(yaw + a)
        static_r = min(ray_box(x, y, dx, dy, rect)
                       for rect in (scene["bounds"], *scene["shelves"]))
        if r + 0.10 < static_r:
            hits.append((x + r * dx, y + r * dy))
    if len(hits) < 3:
        return None
    # 激光看不到货物背面：沿车头方向预留 0.65 m；横向向两侧各扩 0.10 m。
    # 这是本实验的小件占位假设，不是测得的货物尺寸。
    dx, dy = math.cos(yaw), math.sin(yaw)
    xs = [p[0] + u * dx - v * dy for p in hits for u in (0, .65) for v in (-.10, .10)]
    ys = [p[1] + u * dy + v * dx for p in hits for u in (0, .65) for v in (-.10, .10)]
    return tuple(round(i, 3) for i in (min(xs), min(ys), max(xs), max(ys)))


class BlockReplanner:
    def __init__(self, max_replans=1):
        if max_replans not in (1, 2):
            raise ValueError("同一目标只支持一次或两次改道")
        self.limit = max_replans
        self.leg, self.boxes = None, []
        self.since, self.first, self.last_t = None, None, None
        self.events = []

    def clear_observation(self):
        self.since = self.first = self.last_t = None

    def sample(self, stamp, pose, ranges, angles, scene, leg, goal):
        from .core import route, linefree
        if self.leg != leg:
            self.clear_observation()
            self.leg, self.boxes = leg, []
        if len(self.boxes) >= self.limit:
            return None
        box = observed_box(pose, ranges, angles, scene)
        # 两个外推矩形间净距不足 0.16 m 时无法有把握地区分，按同处占位处理。
        # 该判断只做几何关联：相邻货物可能被合并，视角差异大也可能把同物分开。
        if box is None or any(math.hypot(max(0, old[0]-box[2], box[0]-old[2]),
                                         max(0, old[1]-box[3], box[1]-old[3])) <= .16
                              for old in self.boxes):
            self.clear_observation()
            return None
        if (self.first is None or max(abs(a - b) for a,b in zip(box, self.first)) > .06
                or not 0 < stamp - self.last_t <= .15):
            self.since, self.first = stamp, box
        self.last_t = stamp
        if stamp - self.since < 2.0 - 1e-7:
            return None
        self.boxes.append(box)
        event = {"time_s": round(stamp,3), "leg": leg + 1, "observation_start_s": round(self.since,3),
                 "observed_box_m": list(box)}
        if self.limit == 2:
            event.update(attempt=len(self.boxes), pose_m_rad=[round(v, 6) for v in pose],
                         retained_boxes_m=[list(b) for b in self.boxes])
        self.events.append(event)
        layer = dict(scene, shelves=[*scene["shelves"],*self.boxes])
        try:
            path = route(pose[:2], goal, layer)
            if len(path) < 2 or not all(linefree(a,b,layer) for a,b in zip(path,path[1:])):
                raise ValueError("实际起终点与路径之间净距不足")
        except ValueError:
            event["result"] = "no_path"
            return None
        event.update(result="found", path_m=[list(v) for v in path])
        return path
