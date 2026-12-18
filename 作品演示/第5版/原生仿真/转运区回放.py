#!/usr/bin/env python3
"""用同一 Qt 绘图方法打开窗口、导出图片或录制转运区 ROS 轨迹。"""

import argparse
import bisect
import json
import math
import os
from pathlib import Path
import subprocess
import sys

from PyQt5 import QtCore as C, QtGui as G, QtWidgets as W

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "作品演示/制作工具"))
from 巡检回放 import color, dot, label, line, load, pen, polyline, rect
SCENE = ROOT / "程序源码/inspection_patrol/inspection_patrol/transfer.json"
DATA = ROOT / "试验结果/转运区/ROS双节点"
WIDTH, HEIGHT = 2560, 1440
FPS = 30
RATE = 2.0
TAIL = 1.0
BG, PANEL, EDGE = "#102329", "#173138", "#305057"
INK, SUB, FAINT = "#eef4ed", "#a6bdba", "#759691"
MINT, AMBER, MAP, FLOOR_INK = "#58d9ba", "#ffae73", "#e8eee8", "#152e31"
FLOOR_ROUTE, RACK = "#007a68", "#688183"
STATES = {
    "tracking": ("前往检查点", MINT),
    "yield": ("停车让行", AMBER),
    "inspect": ("到点检查", MINT),
    "complete": ("四点巡检完成", MINT),
    "blocked": ("占道超时，任务退出", AMBER),
}


def load_case(case, path):
    scene, rows = load(SCENE, path / "轨迹.csv")
    info = json.loads((path / "指标.json").read_text(encoding="utf-8"))
    if info["map"] != "transfer" or not info["runtime"].startswith("ROS 2 Humble"):
        raise ValueError("请使用转运区 ROS 双节点原始 CSV 和 JSON。")
    if info["case"] != case or len(rows) != info["steps"]:
        raise ValueError("工况或记录帧数不一致。")
    return scene, rows, info


class Replay:
    def __init__(self, sources):
        self.clips = []
        self.total_frames = 0
        for name, source in sources:
            scene, rows, info = load_case(name, source)
            times = [r["t"] for r in rows]
            first_yield = next((r for r in rows if r["state"] == "yield"), None)
            next_move = next(
                (r["t"] for r in rows
                 if first_yield and r["t"] > first_yield["t"] and r["v"] > 0),
                None,
            )
            if first_yield is None:
                raise ValueError("该轨迹没有让行记录。")
            end = self.total_frames + math.ceil(times[-1] * FPS / RATE) + 1 + round(TAIL * FPS)
            self.clips.append((self.total_frames, end, scene, rows, times, info, first_yield, next_move))
            self.total_frames = end

    def frame(self, n):
        for start, end, *clip in self.clips:
            if n < end:
                return min((max(n, start) - start) * RATE / FPS, clip[2][-1]), clip
        return self.clips[-1][4][-1], self.clips[-1][2:]

    def draw(self, painter, n):
        self.paint(painter, *self.frame(n))

    def paint(self, p, t, clip):
        sc, rows, times, info, first_yield, next_move = clip
        i = bisect.bisect_right(times, t + 1e-9) - 1
        r = rows[i]
        a, b = r, rows[min(i + 1, len(rows) - 1)]
        part = (t - a["t"]) / (b["t"] - a["t"]) if a is not b else 0.0
        part = max(0.0, min(1.0, part))

        def lerp(k):
            return a[k] + part * (b[k] - a[k])

        yaw_delta = math.atan2(math.sin(b["yaw"] - a["yaw"]), math.cos(b["yaw"] - a["yaw"]))
        yaw = a["yaw"] + part * yaw_delta
        blocked = info["case"] == "blocked"
        stage, stage_color = STATES[r["state"]]
        p.setRenderHint(G.QPainter.Antialiasing)
        p.setRenderHint(G.QPainter.TextAntialiasing)
        p.fillRect(C.QRectF(0, 0, WIDTH, HEIGHT), color(BG))
        # 固定页眉。切换到持续占道时明确显示另一次任务。
        label(p, 70, 54, "转运区巡检  /  第五版", 26, MINT, 65)
        label(p, 70, 124, "持续占道：停车退出" if blocked else "横穿让行：四点巡检", 62, INK, 75)
        label(p, 1826, 59, "独立对照工况" if blocked else "主工况", 26, MINT, 65)
        label(p, 1826, 112, "ROS 2 Humble 双节点", 35, INK, 65)
        dot(p, 2368, 101, 7, MINT)
        label(p, 2388, 110, "回放", 25, SUB)
        line(p, (70, 152), (2490, 152), EDGE, 2)

        self.map(p, sc, rows, info, i, t, first_yield, lerp, yaw)
        self.status(p, sc, info, r, stage, stage_color, t, first_yield, next_move)
        self.chart(p, rows, times, info, i, t, first_yield, next_move)

        line(p, (70, 1373), (2490, 1373), EDGE, 2)
        label(p, 70, 1416, "第 5 版转运区 · ROS 双节点实际仿真记录", 26, SUB)
        label(p, 1480, 1416, "0.1 秒采样 · 位姿在相邻记录间插值 · 无实机", 25, SUB)
        label(p, 2328, 1416, "2× 回放", 27, MINT, 65)

    def map(self, p, sc, rows, info, i, t, first_yield, lerp, yaw):
        rect(p, 70, 174, 1668, 914, PANEL, EDGE, 2, 15)
        label(p, 110, 228, "转运区俯视", 36, INK, 67)
        label(p, 1440, 224, "等比坐标 · 米", 25, SUB)
        xmin, ymin, xmax, ymax = sc["bounds"]
        scale = 85
        left, top = 371, 249
        right, bottom = left + (xmax - xmin) * scale, top + (ymax - ymin) * scale

        def xy(x, y):
            return left + (x - xmin) * scale, top + (ymax - y) * scale

        rect(p, left, top, right - left, bottom - top, MAP, "#9aaeaa", 2, 3)
        for xx in range(int(xmin), int(xmax) + 1):
            x, _ = xy(xx, ymin)
            line(p, (x, top + 1), (x, bottom - 1), "#c9d7d0", 1)
            label(p, x - 9, bottom + 37, xx, 24, SUB, 50, True)
        for yy in range(int(ymin), int(ymax) + 1):
            _, y = xy(xmin, yy)
            line(p, (left + 1, y), (right - 1, y), "#c9d7d0", 1)
            label(p, left - 42, y + 8, yy, 24, SUB, 50, True)

        for n, (a, b, c, d) in enumerate(sc["shelves"], 1):
            x, y = xy(a, d)
            w, h = (c - a) * scale, (d - b) * scale
            rect(p, x, y, w, h, RACK, "#536e70", 2, 4)
            for col in range(1, 8):
                xx = x + w * col / 8
                line(p, (xx, y + 6), (xx, y + h - 6), "#789393", 1)
            label(p, x + 16, y + 45, "北货架" if n == 2 else "南货架", 24, "#e9f2ec", 60)

        rr = rows[i]
        tail = [xy(r["x"], r["y"]) for r in rows[:i + 1:2]]
        vx, vy = xy(lerp("x"), lerp("y"))
        polyline(p, tail + [(vx, vy)], "#f7faf1", 11)
        polyline(p, tail + [(vx, vy)], FLOOR_ROUTE, 6)
        X, Y = xy(*sc["start"][:2])
        rect(p, X - 5, Y - 5, 10, 10, FLOOR_INK)
        label(p, X - 26, Y + 45, "起点", 22, FLOOR_INK, 65)

        done = {r["id"] for r in info["inspections"] if r["time_s"] <= rr["t"]}
        for n, (x, y) in enumerate(sc["waypoints"], 1):
            X, Y = xy(x, y)
            target = n == rr["waypoint"] and n not in done
            dot(p, X, Y, 19, FLOOR_ROUTE if n in done else MAP, FLOOR_ROUTE, 4 if target else 2)
            label(p, X - 7, Y + 8, n, 24, "#f8fff7" if n in done else FLOOR_ROUTE, 70, True)

        x, y = xy(lerp("obstacle_x"), lerp("obstacle_y"))
        radius = sc["moving_radius"] * scale
        dot(p, x, y, radius + 3, "#f7efe1")
        dot(p, x, y, radius, "#d97846", "#97492d", 2)

        # 虚线表示已定义的横穿路线，不表示 LiDAR 原始记录。
        c0, c1 = (xy(*pt) for pt in sc["crossing"])
        if x > c0[0] + radius + 4:
            line(p, c0, (x - radius - 4, y), "#af6139", 2, C.Qt.DashLine)
        if info["case"] == "crossing" and x + radius + 5 < c1[0]:
            line(p, (x + radius + 5, y), c1, "#af6139", 2, C.Qt.DashLine)
        if t > first_yield["t"] and rr["state"] not in ("yield", "blocked"):
            X, Y = xy(first_yield["x"], first_yield["y"])
            dot(p, X, Y, 11, "#fcf4e5", "#bd632d", 3)
        vr = sc["robot_radius"] * scale
        dot(p, vx, vy, vr + 3, "#f7faf1")
        dot(p, vx, vy, vr, FLOOR_ROUTE, FLOOR_INK, 2)
        x, y = math.cos(yaw), -math.sin(yaw)
        line(p, (vx - x * 3, vy - y * 3), (vx + x * (vr + 13), vy + y * (vr + 13)), FLOOR_INK, 5)
        dot(p, vx, vy, 4, "#c6f5e6")
        if rr["state"] in ("yield", "blocked"):
            p.setPen(pen("#b5682e", 2, C.Qt.DashLine))
            p.setBrush(C.Qt.NoBrush)
            p.drawEllipse(C.QPointF(vx, vy), vr + 10, vr + 10)

        LX = 1303
        label(p, LX, 351, "图例", 29, INK, 64)
        for j, (c, title) in enumerate(((MINT, "底盘走过的路线"), (AMBER, "行人模型"), ("#a1b7b5", "矩形货架"))):
            yy = 422 + 64 * j
            dot(p, LX + 9, yy - 8, 8, c)
            label(p, LX + 33, yy, title, 26, SUB)
        label(p, LX, 706, "指北 / 比例", 25, SUB, 58)
        xx, yy = LX + 14, 784
        line(p, (xx, yy), (xx, yy - 36), MINT, 3)
        line(p, (xx - 8, yy - 26), (xx, yy - 36), MINT, 3)
        line(p, (xx + 8, yy - 26), (xx, yy - 36), MINT, 3)
        label(p, xx + 25, yy - 7, "北", 25, SUB)
        line(p, (LX, 836), (LX + scale, 836), INK, 4)
        label(p, LX + scale + 18, 845, "1 米", 25, SUB)

    def status(self, p, sc, info, r, stage, stage_color, t, yield_start, next_move):
        left, x = 1772, 1828
        rect(p, left, 174, 718, 1176, PANEL, EDGE, 2, 15)
        label(p, x, 232, "任务记录", 38, INK, 68)
        label(p, 2263, 231, "仿真时间", 26, SUB)
        label(p, x, 308, stage, 46, stage_color, 72)
        label(p, 2250, 306, f'{t:05.1f} s', 35, INK, 62, True)
        line(p, (x, 338), (2434, 338), EDGE)
        if r["state"] in ("blocked", "complete"):
            since = info["wait_s"]
        elif t < yield_start["t"]:
            since = 0.0
        elif next_move is None or t < next_move:
            since = min(t - yield_start["t"], info["wait_s"])
        else:
            since = info["wait_s"]
        label(p, x, 394, "前进速度指令", 25, SUB)
        label(p, 2143, 394, "累计让行", 25, SUB)
        label(p, x, 456, f'{r["v"]:.2f} m/s', 43, INK, 62, True)
        label(p, 2143, 456, f'{since:.1f} s', 43, stage_color if since else INK, 62, True)
        line(p, (x, 490), (2434, 490), EDGE)
        label(p, x, 549, "检查点", 36, INK, 65)
        complete = {rec["id"]: rec for rec in info["inspections"] if rec["time_s"] <= r["t"]}
        label(p, 2300, 548, f'{len(complete)} / {len(sc["waypoints"])}', 32, MINT, 60, True)
        for n, (wp_x, wp_y) in enumerate(sc["waypoints"], 1):
            y = 615 + (n - 1) * 98
            record = complete.get(n)
            current = n == r["waypoint"] and not record
            rd = 20
            dot(p, x + rd, y, rd, MINT if record else PANEL, MINT if current or record else EDGE, 2)
            label(p, x + 13, y + 8, n, 23, FLOOR_INK if record else INK, 68, True)
            label(p, x + 59, y + 9, f'({wp_x:4.2f}, {wp_y:4.2f})', 27, INK if record or current else SUB, 55, True)
            if record:
                label(p, 2240, y + 9, f'{record["time_s"]:4.1f} s', 27, MINT, 65, True)
            elif current:
                label(p, 2240, y + 9, "未到达" if r["state"] == "blocked" else "进行中", 25, AMBER if r["state"] == "blocked" else INK)
            else:
                label(p, 2240, y + 9, "待检查", 25, FAINT)
        rect(p, x, 975, 606, 314, "#11292e", EDGE, 2, 10)
        if info["case"] == "blocked":
            top = "另一组试验"
            notes = ["行人一直停在通道中。", "控制器等待满 12 秒后退出。", "保持零速度指令，未到达第一点。"] if r["state"] == "blocked" else ["行人一直停在通道中。", "占道达到设定等待上限时，", "底盘会停止本轮巡检。"]
        elif r["state"] == "complete":
            top, notes = "本轮完成", [f'横穿时停车 {info["wait_s"]:.1f} 秒。', "四个检查点全部完成。",
                                   f'仿真用时 {info["duration_s"]:.1f} 秒。']
        elif r["state"] == "yield":
            top, notes = "前路被占用", ["前方进入停车判据，", "速度指令降至零。", "通道空出后继续巡检。"]
        elif r["waypoint"] >= 2:
            top, notes = "绕货架进入检查点", ["第三点位于两排货架之间。", "直线穿架，路线须从端头绕行。", "绿色线段为记录的已走路线。"]
        else:
            top, notes = "从西侧通道起步", ["底盘向北行驶。", "第一点在西侧通道末端。", "橙色圆盘为横穿行人模型。"]
        label(p, x + 28, 1037, top, 32, MINT, 68)
        for n, note in enumerate(notes):
            label(p, x + 28, 1100 + n * 52, note, 29, INK)

    def chart(self, p, rows, times, info, i, t, start, next_move):
        rect(p, 70, 1106, 1668, 244, PANEL, EDGE, 2, 15)
        label(p, 110, 1163, "前进速度指令", 28, INK, 65)
        label(p, 1478, 1158, "橙区：停车让行", 25, SUB)
        left, right, top, bottom = 218, 1688, 1184, 1296
        end = times[-1]
        def X(t):
            return left + (right - left) * t / end

        def Yi(v):
            return bottom - (bottom - top) * v / 0.70
        for v in (0.0, 0.3, 0.6):
            y = Yi(v)
            line(p, (left, y), (right, y), EDGE, 1)
            label(p, 113, y+7, f'{v:.1f}', 23, SUB, 50, True)
        label(p, 111, 1224, "m/s", 20, SUB, 50, True)
        x0, x1 = X(start["t"]), X(next_move if next_move is not None else end)
        rect(p, x0, top, x1-x0, bottom-top, "#644433")
        all_pts = [(X(r["t"]), Yi(r["v"])) for r in rows]
        polyline(p, all_pts, "#698d88", 2)
        polyline(p, all_pts[:i+1], MINT, 5)
        xx = X(t)
        line(p, (xx, top-2), (xx, bottom+8), "#f5f3e9", 2)
        dot(p, xx, Yi(rows[i]["v"]), 5, MINT)
        ticks = [0, 4, 8, end] if info["case"] == "blocked" else [0, 10, 20, 30, 40, 50, end]
        for n in ticks:
            label(p, min(right - 43, X(n)-7), 1330, f'{n:g}', 21, SUB, 50, True)
        label(p, right + 6, 1330, "s", 21, SUB, 50, True)


class Window(W.QWidget):
    def __init__(self, replay):
        super().__init__()
        self.replay, self.n, self.frozen = replay, 0, False
        self.setWindowTitle("转运区巡检回放")
        self.resize(1280, 720)
        self.timer = C.QTimer(self)
        self.timer.timeout.connect(self.advance)

    def advance(self):
        if not self.frozen and self.n + 1 < self.replay.total_frames:
            self.n += 1
            self.update()

    def keyPressEvent(self, e):
        if e.key() == C.Qt.Key_Space:
            self.frozen = not self.frozen
        elif e.key() in (C.Qt.Key_Left, C.Qt.Key_Right, C.Qt.Key_Home):
            self.n = (
                0 if e.key() == C.Qt.Key_Home else
                max(0, min(self.replay.total_frames - 1, self.n + (FPS if e.key() == C.Qt.Key_Right else -FPS)))
            )
            self.update()

    def paintEvent(self, event):
        p = G.QPainter(self)
        p.fillRect(self.rect(), color(BG))
        rt = min(self.width() / WIDTH, self.height() / HEIGHT)
        p.translate((self.width() - WIDTH * rt) / 2, (self.height() - HEIGHT * rt) / 2)
        p.scale(rt, rt)
        self.replay.draw(p, self.n)
        p.end()


def image_at(replay, n, img=None):
    if img is None:
        img = G.QImage(WIDTH, HEIGHT, G.QImage.Format_RGB32)
    painter = G.QPainter(img)
    replay.draw(painter, n)
    painter.end()
    return img


def verify_window(app, window):
    window.resize(WIDTH, HEIGHT)
    window.show()
    app.processEvents()
    def raw(img):
        view = img.constBits()
        view.setsize(img.sizeInBytes())
        return view.asstring(img.sizeInBytes())
    at = {0, FPS, 2 * FPS, 10 * FPS, window.replay.total_frames - 1}
    at |= {clip[0] for clip in window.replay.clips}
    for n in sorted(at):
        window.n = n
        window.repaint()
        assert raw(window.grab().toImage().convertToFormat(G.QImage.Format_RGB32)) == raw(image_at(window.replay, n)), n
    print(f"窗口与编码前图像：{len(at)} 帧在 2560×1440 逐字节一致")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--video", type=Path)
    p.add_argument("--poster", type=Path)
    p.add_argument("--check-window", action="store_true")
    p.add_argument("--crf", type=float, default=19)
    p.add_argument("--crossing-dir", type=Path, default=DATA / "巡检")
    p.add_argument("--blocked-dir", type=Path, default=DATA / "持续占道")
    a = p.parse_args()
    if a.video or a.poster or a.check_window:
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        os.environ.setdefault("QT_SCALE_FACTOR", "1")
    app = W.QApplication(sys.argv[:1])
    replay = Replay((("crossing", a.crossing_dir), ("blocked", a.blocked_dir)))
    window = Window(replay)
    if a.check_window:
        verify_window(app, window)
    if a.poster:
        if not image_at(replay, 615).save(str(a.poster)):
            raise OSError(f"未能保存 {a.poster}")
    if a.video:
        cmd = [
            "ffmpeg", "-y", "-hide_banner", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt",
            "bgra", "-s", f"{WIDTH}x{HEIGHT}", "-r", str(FPS), "-i", "pipe:0", "-an",
            "-c:v", "libx264", "-threads", "2", "-preset", "veryfast", "-crf", str(a.crf), "-pix_fmt",
            "yuv420p", "-movflags", "+faststart", str(a.video)
        ]
        img = G.QImage(WIDTH, HEIGHT, G.QImage.Format_RGB32)
        with subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
            for n in range(replay.total_frames):
                ptr = image_at(replay, n, img).constBits()
                ptr.setsize(img.sizeInBytes())
                proc.stdin.write(ptr)
            proc.stdin.close()
            if proc.wait():
                raise RuntimeError("FFmpeg 编码失败。")
    if not (a.check_window or a.video or a.poster):
        window.show()
        window.timer.start(round(1000 / FPS))
        return app.exec_()
    return 0


if __name__ == "__main__":
    sys.exit(main())
