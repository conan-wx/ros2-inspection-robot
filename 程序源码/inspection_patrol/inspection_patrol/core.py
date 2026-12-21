"""米制二维巡检：静态栅格规划、激光停车和理想差速底盘。"""

import argparse, csv, heapq, json, math
from pathlib import Path
from importlib.resources import files

from . import 定向 as heading
from .release import ClearToGo
from .walker import CASES as WALK_CASES, walker_xy

MAP_FILES = {"warehouse": "scene.json", "transfer": "transfer.json", "gate": "gate.json", "junction": "junction.json"}


def load_scene(map_id):
    """只接受随包发布的地图，两个 ROS 节点据同一个名称各自加载。"""
    if map_id not in MAP_FILES:
        raise ValueError("未知地图：" + str(map_id))
    return json.loads(files(__package__).joinpath(MAP_FILES[map_id]).read_text(encoding="utf-8"))


SCENE = load_scene("warehouse")
DT = 0.1
RANGES = tuple(-math.pi + i * math.pi / 60 for i in range(120))
DTYPE = (
    "t",
    "x",
    "y",
    "yaw",
    "v",
    "w",
    "obstacle_x",
    "obstacle_y",
    "clearance",
    "waypoint",
    "state",
)
TERMINAL = {"complete", "blocked", "timeout", "collision", "alignment_timeout"}


def clamp(x, a, b):
    return max(a, min(b, x))


def angle(x):
    return math.atan2(math.sin(x), math.cos(x))


def dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def rect_dist(x, y, rect):
    l, b, r, t = rect
    return math.hypot(max(l - x, 0, x - r), max(b - y, 0, y - t))


def static_gap(x, y, scene=SCENE):
    l, b, r, t = scene["bounds"]
    return min(
        x - l, r - x, y - b, t - y, *(rect_dist(x, y, s) for s in scene["shelves"])
    )


def person(t, case, scene=SCENE):
    a, b = scene["crossing"]
    stop = scene["crossing_stop"]
    if case == "empty":
        return tuple(b)
    if case == "blocked":
        return tuple(stop)
    sf = clamp((t - 0.1) / 1.5, 0.0, 1.0)
    if t < 5.0:
        return tuple(a[i] + (stop[i] - a[i]) * sf for i in (0, 1))
    sf = clamp((t - 5.0) / 3.0, 0.0, 1.0)
    return tuple(stop[i] + (b[i] - stop[i]) * sf for i in (0, 1))


def body_gap(x, y, ob, scene=SCENE):
    return (
        min(static_gap(x, y, scene), dist((x, y), ob) - scene["moving_radius"])
        - scene["robot_radius"]
    )


def world_obstacles(t, case, scene):
    """只在世界与记录器侧读取场景真值；导航器接收独立的静态地图。"""
    if case in WALK_CASES:
        return (walker_xy(t,case,scene),)
    if case == "double":
        if "double_blocks" not in scene:
            raise ValueError("双占位工况需要 junction 地图")
        return tuple(tuple(x) for x in scene["double_blocks"])
    return (person(t, case, scene),)


def nav_map(scene):
    keys = ("bounds","shelves","waypoints","robot_radius","inspection_headings_deg")
    return {k: scene[k] for k in keys if k in scene}


def world_gap(x, y, obs, scene):
    return min(body_gap(x, y, ob, scene) for ob in obs)


def world_scan(pose, obs, scene):
    if len(obs) == 1:
        return scan(pose, obs[0], scene)
    # 同一束取离车最近的交点。控制器收到 120 个距离，不携带圆心、标签或个数。
    return [min(col) for col in zip(*(scan(pose, ob, scene) for ob in obs))]


def fields(case):
    if case in WALK_CASES:
        return (*DTYPE, "corridor_hit", "clear_count", "release_state")
    return (*DTYPE, "obstacle2_x", "obstacle2_y") if case == "double" else DTYPE


def ray_box(x, y, dx, dy, b):
    tmin, tmax = -math.inf, math.inf
    for s, d, lo, hi in ((x, dx, b[0], b[2]), (y, dy, b[1], b[3])):
        if abs(d) < 1e-12:
            if not lo <= s <= hi:
                return math.inf
        else:
            a, k = (lo - s) / d, (hi - s) / d
            tmin, tmax = max(tmin, min(a, k)), min(tmax, max(a, k))
            if tmin > tmax:
                return math.inf
    if tmax < 0:
        return math.inf
    return tmin if tmin >= 0 else tmax


def scan(pose, ob, scene=SCENE):
    x, y, yaw = pose
    cx, cy = ob
    ox, oy = cx - x, cy - y
    radius = scene["moving_radius"]
    z = []
    for i in RANGES:
        dx, dy = math.cos(i + yaw), math.sin(i + yaw)
        proj = ox * dx + oy * dy
        h = radius * radius - (ox * ox + oy * oy - proj * proj)
        hit = math.inf
        if h >= 0 and proj > 0:
            hit = max(0.0, proj - math.sqrt(h))
        z.append(
            min(
                8.0,
                hit,
                ray_box(x, y, dx, dy, scene["bounds"]),
                *(ray_box(x, y, dx, dy, r) for r in scene["shelves"]),
            )
        )
    return z


def linefree(a, b, sc):
    n = max(1, math.ceil(dist(a, b) / 0.05))
    return all(
        static_gap(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n, sc)
        >= sc["robot_radius"] + 0.21
        for i in range(n + 1)
    )


def route(start, goal, sc=SCENE):
    grid = 0.2

    def idx(p):
        return (round(p[0] / grid), round(p[1] / grid))

    def xy(p):
        return (p[0] * grid, p[1] * grid)

    s, g = idx(start), idx(goal)
    frontier = [(dist(s, g), 0.0, s)]
    parent = {s: None}
    d = {s: 0.0}
    visited = set()
    while frontier:
        _, cost, a = heapq.heappop(frontier)
        if a == g:
            break
        if a in visited:
            continue
        visited.add(a)
        for dx, dy in [
            (1, 0),
            (0, 1),
            (-1, 0),
            (0, -1),
            (1, 1),
            (-1, 1),
            (1, -1),
            (-1, -1),
        ]:
            b = (a[0] + dx, a[1] + dy)
            nc = cost + math.hypot(dx, dy)
            if nc >= d.get(b, math.inf) or not linefree(xy(a), xy(b), sc):
                continue
            d[b] = nc
            parent[b] = a
            heapq.heappush(frontier, (nc + dist(b, g), nc, b))
    if g not in parent:
        raise ValueError("检查点不可达")
    p = g
    nodes = []
    while p is not None:
        nodes.append(xy(p))
        p = parent[p]
    nodes.reverse()
    nodes[0] = tuple(start[:2])
    nodes[-1] = tuple(goal)
    compact = [nodes[0]]
    i = 0
    while i < len(nodes) - 1:
        j = len(nodes) - 1
        while j > i + 1 and not linefree(nodes[i], nodes[j], sc):
            j -= 1
        compact.append(nodes[j])
        i = j
    return compact


class Controller:
    """仅用里程计、扫描、已知货架地图和检查点；不读取动态障碍真值。"""

    def __init__(self, scene=SCENE, replan_on_block=False, max_replans=1, clear_frames=1, record_release=False, heading_check=False):
        from .detour import BlockReplanner
        self.gate = ClearToGo(clear_frames)
        self.record_release = record_release or clear_frames != 1
        if replan_on_block and clear_frames != 1:
            raise ValueError("本次三帧起步试验不与绕行叠加")
        self.observation = [-1, 0, "none"]
        self.replanner = BlockReplanner(max_replans) if replan_on_block else None
        self.sc = nav_map(scene)
        self.heading = heading.HeadingGate() if heading_check else None
        if self.heading and len(self.sc.get("inspection_headings_deg", [])) != len(self.sc["waypoints"]):
            raise ValueError("本地图未定义各检查点的目标航向")
        self.heading_s = None
        self.heading_stamp = None
        self.heading_command = (0.0, 0.0)
        self.wp = 0
        self.seg = 1
        self.poly = None
        self.state = "tracking"
        self.wait = 0.0
        self.dwell = 0.0
        self.v = 0.0
        self.arrivals = []
        self.wait_steps = 0

    def step(self, t, pose, ranges, dt=DT):
        if self.heading:
            stamp = round(t * 1e9)
            if self.heading_stamp is not None and stamp <= self.heading_stamp:
                return self.heading_command if stamp==self.heading_stamp else (0.0, 0.0)
            self.heading_stamp = stamp
            self.heading_command = self._step(t, pose, ranges, dt)
            return self.heading_command
        return self._step(t, pose, ranges, dt)

    def _step(self, t, pose, ranges, dt):
        self.observation = [-1, 0, "none"]
        if self.state in TERMINAL:
            return 0.0, 0.0
        x, y, yaw = pose
        goal = self.sc["waypoints"][self.wp]
        if self.poly is None:
            self.poly = route((x, y), goal, self.sc)
            self.seg = 1
        if self.heading:
            inside = dist(pose, goal) <= heading.RADIUS
            target = math.radians(self.sc["inspection_headings_deg"][self.wp])
            state, w = self.heading.observe(self.heading_stamp, inside, heading.error(target,yaw))
            self.heading_s = round(self.heading.duration,3)
            if inside:
                self.v = 0.0
                self.state = state
                if state == "signed":
                    self.arrivals.append((self.wp+1,round(t,3),round(dist(pose,goal),4)))
                    self.wp += 1
                    self.poly = None
                    self.heading.reset()
                    self.state = "complete" if self.wp == len(self.sc["waypoints"]) else "inspect_heading"
                return 0.0, w
        elif dist(pose, goal) <= 0.095:
            self.v = 0.0
            self.dwell += dt
            self.state = "inspect"
            if self.dwell >= 0.8 - 1e-7:
                self.arrivals.append(
                    (self.wp + 1, round(t, 3), round(dist(pose, goal), 4))
                )
                self.dwell = 0.0
                self.wp += 1
                self.poly = None
                if self.wp == len(self.sc["waypoints"]):
                    self.state = "complete"
            return 0.0, 0.0
        while self.seg < len(self.poly) - 1 and dist(pose, self.poly[self.seg]) < 0.12:
            self.seg += 1
        px, py = self.poly[self.seg]
        err = angle(math.atan2(py - y, px - x) - yaw)
        w = clamp(2.7 * err, -1.35, 1.35)
        v = min(0.62, 1.35 * dist(pose, (px, py))) * max(0.0, math.cos(err)) ** 3
        if abs(err) > 0.75:
            v = 0.0
        # 以前进方向上的有界制动走廊作停车判据。停车后保留同一保护距离，避免反复点动。
        limit = 0.71 if self.state == "yield" else 0.55 + 0.18 * max(self.v, 0.0)
        hazard = any(
            0 < rr * math.cos(a) < limit and abs(rr * math.sin(a)) < 0.275
            for a, rr in zip(RANGES, ranges)
        )
        wants_stop = hazard and abs(err) < 0.70
        if self.record_release:
            valid = len(ranges) == len(RANGES) and all(math.isfinite(r) and r >= 0 for r in ranges)
            # 一帧是第7版原有的停车逻辑；记录器只旁听，不能改动它的速度或超时。
            if self.gate.frames == 3:
                occupied = hazard if self.gate.since is not None else wants_stop
                wants_stop = self.gate.observe(t, occupied, valid, dt)
            else:
                self.gate.observe(t, wants_stop, valid, dt)
            self.observation = [int(hazard), self.gate.count, self.gate.decision]
        if wants_stop:
            self.v = 0.0
            self.wait += dt
            self.wait_steps += 1
            if self.replanner is not None:
                path = self.replanner.sample(t, pose, ranges, RANGES, self.sc, self.wp, goal)
                if path is not None:
                    self.poly, self.seg = path, 1
            expired = (self.gate.decision == "expired" if self.gate.frames == 3 else self.wait >= 12.0-1e-7)
            self.state = "blocked" if expired else "yield"
            return 0.0, 0.0
        if self.replanner is not None:
            self.replanner.clear_observation()
        self.state = "tracking"
        self.wait = 0.0
        self.v = clamp(v, max(0.0, self.v - 0.9 * dt), self.v + 0.60 * dt)
        return self.v, w


def advance(pose, v, w, dt=DT):
    x, y, a = pose
    if abs(w) < 1e-9:
        return (x + v * math.cos(a) * dt, y + v * math.sin(a) * dt, angle(a + w * dt))
    b = a + w * dt
    return (
        x + v / w * (math.sin(b) - math.sin(a)),
        y - v / w * (math.cos(b) - math.cos(a)),
        angle(b),
    )


def run(case="crossing", limit=120.0, scene=SCENE, replan_on_block=False, max_replans=1, clear_frames=1, heading_check=False, lock_first_turn=False, heading_rows=None):
    if lock_first_turn and not heading_check:
        raise ValueError("转向卡住对照只用于定向试验")
    c = Controller(nav_map(scene), replan_on_block, max_replans, clear_frames, case in WALK_CASES, heading_check)
    p = tuple(scene["start"])
    rows = []
    length = 0.0
    mind = math.inf
    for k in range(round(limit / DT) + 1):
        t = k * DT
        obs = world_obstacles(t, case, scene)
        g = world_gap(*p[:2], obs, scene)
        mind = min(mind, g)
        if g < 0:
            c.state = "collision"
        if t >= limit and c.state not in TERMINAL:
            c.state = "timeout"
        wp = c.wp
        v, w = c.step(t, p, world_scan(p, obs, scene))
        actual_w = heading.applied_turn(lock_first_turn, wp+1, p, scene["waypoints"][wp], w)
        if heading_rows is not None:
            heading_rows.append(heading.frame(t,wp+1,p,scene,c.heading_s if heading_check else "",
                c.wp!=wp,v,w,v,actual_w,c.state))
        w = actual_w
        rows.append(
            [
                round(t, 3),
                *[round(y, 7) for y in p],
                round(v, 6),
                round(w, 6),
                *[round(y, 6) for y in obs[0]],
                round(g, 6),
                min(wp + 1, len(scene["waypoints"])),
                c.state,
                *[round(z, 6) for ob in obs[1:] for z in ob],
                *(c.observation if case in WALK_CASES else []),
            ]
        )
        if c.state in TERMINAL:
            break
        nxt = advance(p, v, w)
        length += dist(p, nxt)
        p = nxt
    report = {
        "case": case,
        "status": c.state,
        "steps": len(rows),
        "duration_s": round(t, 3),
        "distance_m": round(length, 5),
        "min_clearance_m": round(mind, 5),
        "sample_dt_s": DT,
        "wait_s": round(c.wait_steps * DT, 3),
        "waypoints_reached": len(c.arrivals),
        "inspections": [
            {"id": i, "time_s": t, "position_error_m": d} for i, t, d in c.arrivals
        ],
    }
    if case in WALK_CASES or clear_frames != 1:
        report["release_frames"] = clear_frames
        report["release_events"] = c.gate.events
    if c.replanner is not None:
        report["replans"] = c.replanner.events
    return rows, report


def main():
    p = argparse.ArgumentParser()
    p.add_argument(
        "--case", choices=["empty", "crossing", "blocked", "double", *WALK_CASES], default="crossing"
    )
    p.add_argument("--map", choices=tuple(MAP_FILES), default="warehouse")
    p.add_argument("--replan-on-block", action="store_true", help="允许对持续占道重新规划（次数见 --max-replans）")
    p.add_argument("--max-replans", type=int, choices=(1,2), default=1, help="同一检查点的占位规划次数上限；需同时开启 --replan-on-block")
    p.add_argument("--clear-frames", type=int, choices=(1,3), default=1, help="停车后起步所需连续净空帧数")
    p.add_argument("--heading-check", action="store_true", help="仓库检查点须原地对准并停足 0.8 s")
    p.add_argument("--record-heading", action="store_true", help="另存航向、指令与执行量逐拍记录")
    p.add_argument("--lock-first-turn", action="store_true", help="世界在首点位置圈内锁定转向，仅用于定向负例")
    p.add_argument("--output", type=Path)
    a = p.parse_args()
    if (a.heading_check or a.record_heading) and a.map != "warehouse":
        p.error("请使用含目标朝向的 warehouse 地图")
    if a.lock_first_turn and not a.heading_check:
        p.error("--lock-first-turn 只用于 --heading-check")
    stem = a.case if a.map == "warehouse" else a.map + "-" + a.case
    if a.heading_check:
        stem += "-定向" + ("-卡转" if a.lock_first_turn else "")
    a.output = a.output or Path("复现输出") / (stem + (("-detour2" if a.max_replans==2 else "-detour") if a.replan_on_block else "") + ("-clear3" if a.clear_frames == 3 else ""))
    heading_rows = [] if a.record_heading or a.heading_check else None
    rows, report = run(a.case,heading_check=a.heading_check, lock_first_turn=a.lock_first_turn, heading_rows=heading_rows, scene=load_scene(a.map), replan_on_block=a.replan_on_block, max_replans=a.max_replans, clear_frames=a.clear_frames)
    if a.map != "warehouse":
        report["map"] = a.map
    a.output.mkdir(parents=True, exist_ok=True)
    if heading_rows is not None:
        heading.save(a.output / "航向.csv", heading_rows)
    with (a.output / "轨迹.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(fields(a.case))
        writer.writerows(rows)
    (a.output / "指标.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    print(json.dumps(report, ensure_ascii=False))


if __name__ == "__main__":
    main()
