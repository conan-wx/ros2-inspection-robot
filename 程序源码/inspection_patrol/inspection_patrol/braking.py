"""直线接近障碍时的延时与有限减速度试验，不接入 ROS 或底盘。"""

import argparse
import csv
from dataclasses import asdict, dataclass
from itertools import product
import json
import math
from pathlib import Path

ROBOT_RADIUS = 0.24
OBSTACLE_RADIUS = 0.30
RADII = ROBOT_RADIUS + OBSTACLE_RADIUS
START_SPEED = 0.90
SCAN_PERIOD = 0.05
CORRIDOR_HALF_WIDTH = 0.64
TRIGGER_CLEARANCE = 0.56
HORIZON = 4.5
MODES = {
    "占道": (1.991, 0.0, 0.0, 0.0, 0.0),
    "慢速横穿": (2.03, -1.20, 0.25, 0.55, 4.5),
    "快速横穿": (2.03, -1.20, 0.50, 1.10, 2.3),
    "近处晚入": (1.58, -1.20, 0.85, 1.35, 1.8),
}
DELIVERY_DELAYS = (0.0, 0.10, 0.20, 0.35)
REACTION_DELAYS = (0.0, 0.10, 0.20, 0.30)
DECELERATIONS = (0.60, 1.20, 2.40)
SCAN_PHASES = (0.0, 0.025)


@dataclass(frozen=True)
class Obstacle:
    x: float
    initial_y: float
    starts: float
    vy: float
    duration: float

    def y(self, t):
        return self.initial_y + self.vy * min(self.duration, max(0.0, t - self.starts))

    def speed(self, t):
        return self.vy if self.starts < t < self.starts + self.duration else 0.0


@dataclass(frozen=True)
class Parameters:
    delivery_s: float
    reaction_s: float
    decel_m_s2: float
    phase_s: float

    def __post_init__(self):
        zs = (self.delivery_s, self.reaction_s, self.decel_m_s2, self.phase_s)
        if not all(math.isfinite(z) for z in zs):
            raise ValueError("延时、减速度、采样相位须为有限数")
        if not (self.delivery_s >= 0 and self.reaction_s >= 0 and self.decel_m_s2 > 0):
            raise ValueError("延时不可为负，减速度须为正")
        if not 0 <= self.phase_s < SCAN_PERIOD:
            raise ValueError("采样相位须位于一个扫描周期内")


def detect(obstacle, phase):
    """找到首个满足制动判据的离散量测。制动开始前底盘尚未改变速度。"""
    for k in range(math.floor((HORIZON - phase) / SCAN_PERIOD + 1e-9) + 1):
        t = phase + k * SCAN_PERIOD
        dx = obstacle.x - START_SPEED * t
        dy = obstacle.y(t)
        if (
            dx >= 0
            and abs(dy) <= CORRIDOR_HALF_WIDTH
            and math.hypot(dx, dy) - RADII <= TRIGGER_CLEARANCE
        ):
            return t
    return None


@dataclass(frozen=True)
class Motion:
    brake: float
    decel: float

    @property
    def stop(self):
        return self.brake + START_SPEED / self.decel

    def x_v(self, t):
        if t <= self.brake:
            return START_SPEED * t, START_SPEED
        if t >= self.stop:
            return START_SPEED * self.brake + START_SPEED**2 / (2 * self.decel), 0.0
        after = t - self.brake
        x = START_SPEED * (self.brake + after) - 0.5 * self.decel * after * after
        return x, max(0.0, START_SPEED - self.decel * after)


def bisect_root(f, left, right):
    ref = f(left)
    for _ in range(55):
        m = (left + right) * 0.5
        if (f(m) > 0.0) == (ref > 0.0):
            left = m
        else:
            right = m
    return (left + right) * 0.5


def quadratic_roots(a, b, c):
    if abs(a) < 1e-15:
        return [-c / b] if abs(b) > 1e-15 else []
    discriminant = b * b - 4 * a * c
    if discriminant < 0:
        return []
    q = -0.5 * (b + math.copysign(math.sqrt(discriminant), b))
    return (q / a, c / q) if q else (-b / (2 * a),)


def critical_points(dx0, dx1, dx2, dy0, dy1, h):
    """对平方距离求导；先按导数的极值分段，再二分所有内部实根。"""
    p0 = dx0 * dx1 + dy0 * dy1
    p1 = dx1 * dx1 + 2 * dx0 * dx2 + dy1 * dy1
    p2 = 3 * dx1 * dx2
    p3 = 2 * dx2 * dx2

    def derivative(t):
        return p0 + t * (p1 + t * (p2 + t * p3))

    pivots = [
        0.0,
        *sorted(set(q for q in quadratic_roots(3 * p3, 2 * p2, p1) if 0 < q < h)),
        h,
    ]
    points = set(pivots)
    for l, r in zip(pivots, pivots[1:]):
        if derivative(l) * derivative(r) < 0:
            points.add(bisect_root(derivative, l, r))
    return sorted(points)


def continuous_geometry(obstacle, motion):
    breaks = sorted(
        {0.0, HORIZON}
        | {
            z
            for z in (
                obstacle.starts,
                obstacle.starts + obstacle.duration,
                motion.brake,
                motion.stop,
            )
            if 0 < z < HORIZON
        }
    )
    best_d, closest_t = math.inf, None
    contact = None
    for left, right in zip(breaks, breaks[1:]):
        mid = (left + right) * 0.5
        x, v = motion.x_v(left)
        dx0, dx1 = obstacle.x - x, -v
        dx2 = motion.decel * 0.5 if motion.brake < mid < motion.stop else 0.0
        dy0, dy1 = obstacle.y(left), obstacle.speed(mid)

        def gap(t):
            return math.hypot(dx0 + t * (dx1 + dx2 * t), dy0 + dy1 * t) - RADII

        pts = critical_points(dx0, dx1, dx2, dy0, dy1, right - left)
        for t in pts:
            g = gap(t)
            if g < best_d:
                best_d, closest_t = g, left + t
        if contact is None:
            for a, b in zip(pts, pts[1:]):
                if gap(a) <= 1e-10:
                    contact = left + a
                elif gap(b) <= 1e-10:
                    contact = left + (bisect_root(gap, a, b) if gap(b) < -1e-10 else b)
                if contact is not None:
                    break
    return best_d, closest_t, contact


def trial(name, p):
    obstacle = Obstacle(*MODES[name])
    sampled = detect(obstacle, p.phase_s)
    delivered = None if sampled is None else sampled + p.delivery_s
    motion = Motion(
        math.inf if delivered is None else delivered + p.reaction_s, p.decel_m_s2
    )
    clear, closest, contact = continuous_geometry(obstacle, motion)

    def f(x):
        return None if x is None or not math.isfinite(x) else round(x, 7)

    return (
        {
            "工况": name,
            **asdict(p),
            "scan_trigger_s": f(sampled),
            "scan_delivered_s": f(delivered),
            "brake_begin_s": f(motion.brake),
            "nominal_stop_s": f(motion.stop),
            "nominal_stop_x_m": f(motion.x_v(motion.stop)[0])
            if math.isfinite(motion.stop)
            else None,
            "detection_to_stop_m": (
                f(
                    START_SPEED * (p.delivery_s + p.reaction_s)
                    + START_SPEED**2 / (2 * p.decel_m_s2)
                )
                if sampled is not None
                else None
            ),
            "min_clearance_m": f(clear),
            "closest_s": f(closest),
            "first_contact_s": f(contact),
            "status": "接触" if contact is not None else "无接触",
        },
        obstacle,
        motion,
    )


def write_csv(path, rows):
    with path.open("w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def clearance_figure(output, paths, reports):
    """只画至首次接触；不把接触后的自由轨迹重叠画成实车数据。"""
    width, height = 800, 385
    x0, x1, y0, y1 = 79, 751, 308, 93

    def h(t):
        return x0 + (x1 - x0) * t / HORIZON

    def v(g):
        return y0 - (y0 - y1) * g / 2.0

    def line(x, y, xx, yy, stroke, extra=""):
        return f'<line x1="{x:.2f}" y1="{y:.2f}" x2="{xx:.2f}" y2="{yy:.2f}" stroke="{stroke}" {extra}/>'

    def label(x, y, text, extra=""):
        return f'<text x="{x:.2f}" y="{y:.2f}" {extra}>{text}</text>'

    p = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}" role="img" aria-labelledby="title desc">',
        '<title id="title">同一横穿情景下的车身净距</title>',
        '<desc id="desc">零送达延时的最小净距约八厘米。两百毫秒送达延时于一点八八六秒首次接触，曲线在该时刻结束。</desc>',
        '<rect width="800" height="385" fill="#f8fafc"/>',
        '<g font-family="Noto Sans CJK SC, Microsoft YaHei, sans-serif" fill="#223148" font-size="14">',
        label(28, 31, "同一横穿情景下的车身净距", 'font-size="21" font-weight="bold"'),
        label(
            28,
            56,
            "执行反应 100 ms · 减速度 2.40 m/s² · 只改量测送达延时",
            'fill="#556477"',
        ),
        label(x0, 80, "净距 / m", 'font-weight="bold"'),
    ]
    for g in (0.0, 0.5, 1.0, 1.5, 2.0):
        y = v(g)
        p += [
            line(
                x0,
                y,
                x1,
                y,
                "#64748b" if g == 0 else "#dbe3ee",
                'stroke-dasharray="5 4"' if g == 0 else "",
            ),
            label(x0 - 12, y + 4, f"{g:.1f}", 'text-anchor="end"'),
        ]
    for t in (0.0, 1.0, 2.0, 3.0, 4.0):
        x = h(t)
        p += [
            line(x, y0, x, y0 + 5, "#64748b"),
            label(x, y0 + 22, f"{t:.0f}", 'text-anchor="middle"'),
        ]
    p += [
        line(x0, y0, x0, y1, "#64748b"),
        label(x1, y0 + 22, "仿真时间 / s", 'text-anchor="end"'),
        line(399, 79, 428, 79, "#127e78", 'stroke-width="3"'),
        label(435, 83, "送达 0 ms"),
        line(534, 79, 563, 79, "#b24531", 'stroke-width="3" stroke-dasharray="5 3"'),
        label(570, 83, "送达 200 ms"),
    ]
    for title, color in (("无接触样例", "#127e78"), ("接触样例", "#b24531")):
        dash = 'stroke-dasharray="5 3"' if title == "接触样例" else ""
        points = " ".join(
            f"{h(q['t_s']):.2f},{v(q['clearance_m']):.2f}" for q in paths[title]
        )
        p.append(
            f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="2.7" {dash}/>'
        )
    clean, late = reports["无接触样例"], reports["接触样例"]
    xc, yc = h(clean["closest_s"]), v(clean["min_clearance_m"])
    xl, yl = h(late["first_contact_s"]), v(0.0)
    for x, y, color in ((xc, yc, "#127e78"), (xl, yl, "#b24531")):
        p.append(
            f'<circle cx="{x:.2f}" cy="{y:.2f}" r="4.5" fill="{color}" stroke="white" stroke-width="1.5"/>'
        )
    p += [
        line(xc, yc - 4, xc + 21, yc - 30, "#127e78"),
        label(
            xc + 25, yc - 32, f"最小 {clean['min_clearance_m']:.3f} m", 'fill="#116560"'
        ),
        line(xl - 4, yl - 1, xl - 22, yl - 22, "#b24531"),
        label(
            xl - 25,
            yl - 23,
            f"{late['first_contact_s']:.3f} s 接触",
            'text-anchor="end" fill="#9c3b29"',
        ),
        label(
            28,
            368,
            "接触曲线止于首次相切；本图只对应离线直线压力试验。",
            'fill="#556477"',
        ),
        "</g></svg>",
    ]
    (output / "净距对照.svg").write_text("\n".join(p) + "\n", encoding="utf-8")


def run_sweep(output):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    rows = [
        trial(name, Parameters(d, r, a, phase))[0]
        for name, d, r, a, phase in product(
            MODES, DELIVERY_DELAYS, REACTION_DELAYS, DECELERATIONS, SCAN_PHASES
        )
    ]
    write_csv(output / "逐次结果.csv", rows)
    results = {}
    for case in MODES:
        group = [r for r in rows if r["工况"] == case]
        results[case] = {
            "总次数": len(group),
            "接触次数": sum(r["status"] == "接触" for r in group),
            "最小净距_m": min(r["min_clearance_m"] for r in group),
        }
    examples = {
        "无接触样例": ("慢速横穿", Parameters(0.0, 0.10, 2.40, 0.025)),
        "接触样例": ("慢速横穿", Parameters(0.20, 0.10, 2.40, 0.025)),
    }
    named = {}
    paths = {}
    for title, (name, params) in examples.items():
        report, obstacle, motion = trial(name, params)
        named[title] = report
        marks = {
            report[k]
            for k in (
                "scan_trigger_s",
                "scan_delivered_s",
                "brake_begin_s",
                "nominal_stop_s",
                "closest_s",
                "first_contact_s",
            )
            if report[k] is not None and report[k] <= HORIZON
        }
        tmax = (
            HORIZON if report["first_contact_s"] is None else report["first_contact_s"]
        )
        times = sorted(
            {i / 50 for i in range(math.floor(tmax * 50) + 1)}
            | {t for t in marks if t <= tmax}
        )
        path = []
        for t in times:
            x, v = motion.x_v(t)
            y = obstacle.y(t)
            path.append(
                {
                    "t_s": t,
                    "robot_x_m": round(x, 7),
                    "robot_v_m_s": round(v, 7),
                    "obstacle_x_m": obstacle.x,
                    "obstacle_y_m": round(y, 7),
                    "clearance_m": round(math.hypot(obstacle.x - x, y) - RADII, 7),
                }
            )
        write_csv(output / (title + ".csv"), path)
        paths[title] = path
    clearance_figure(output, paths, named)
    report = {
        "总次数": len(rows),
        "接触次数": sum(r["status"] == "接触" for r in rows),
        "分组": results,
        **named,
    }
    (output / "汇总.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, default=Path("复现输出/制动"))
    a = p.parse_args()
    data = run_sweep(a.output)
    print(
        f"共 {data['总次数']} 组；{data['接触次数']} 组发生几何接触。结果：{a.output}"
    )


if __name__ == "__main__":
    main()
