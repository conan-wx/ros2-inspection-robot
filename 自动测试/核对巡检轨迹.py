"""独立复算两张地图各三条离线轨迹。仅依据地图、CSV 与指标，不导入仿真引擎。

在仓库根目录运行：python3 自动测试/核对巡检轨迹.py [另一检出目录]
圆盘间距离的变化不大于双方移动路程之和；每个时刻离较近采样端点至多半个周期。
移动障碍在相邻采样间匀速沿直线运动，底盘在该周期保持恒定速度和角速度。
这一下界只适用于这里的离散控制与分段匀速障碍模型。
"""
import csv
import json
import math
import sys
from pathlib import Path


MAP_PATHS = {"warehouse": ("scene.json", ""), "transfer": ("transfer.json", "转运区")}
CASES = {"empty": "无横穿", "crossing": "巡检", "blocked": "持续占道"}


def check(ok, hint):
    if not ok:
        raise ValueError(hint)


def near(actual, expected, tolerance, hint):
    check(math.isfinite(actual) and abs(actual - expected) <= tolerance,
          f"{hint}: 读数 {actual}, 对照 {expected}, 允许差 {tolerance}")


def gap(scene, x, y, ox, oy):
    left, bottom, right, top = scene["bounds"]
    distances = [x-left, y-bottom, right-x, top-y]
    for left, bottom, right, top in scene["shelves"]:
        distances.append(math.hypot(max(left-x, 0, x-right), max(bottom-y, 0, y-top)))
    distances.append(math.hypot(x-ox, y-oy) - scene["moving_radius"])
    return min(distances) - scene["robot_radius"]


def verify(folder, scene, map_id, case):
    meta = json.loads((folder / "指标.json").read_text(encoding="utf-8"))
    with (folder / "轨迹.csv").open(encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    check(meta.get("map", "warehouse") == map_id and meta["case"] == case, "地图或工况不符")
    check(len(rows) == meta["steps"] and len(rows) >= 2, "采样行数")
    dt = meta["sample_dt_s"]
    check(dt > 0, "采样周期")
    points = [tuple(float(row[k]) for k in ("t", "x", "y", "obstacle_x", "obstacle_y"))
              for row in rows]
    for value, ref in zip((*points[0][1:3], float(rows[0]["yaw"])), scene["start"]):
        near(value, ref, 1e-6, "起始位姿")
    near(points[0][0], 0, 1e-9, "起始时刻")
    near(points[-1][0], meta["duration_s"], 1e-9, "任务时长")
    clearance = [gap(scene, *p[1:]) for p in points]
    for i, (value, row) in enumerate(zip(clearance, rows)):
        near(float(row["clearance"]), value, 2e-6, f"第 {i+1} 帧净距")
    near(min(clearance), meta["min_clearance_m"], 1e-5, "最小采样净距")

    lower = math.inf
    distance = 0.0
    for i, (p, q) in enumerate(zip(points, points[1:])):
        near(q[0]-p[0], dt, 1e-8, "相邻时间")
        car = abs(float(rows[i]["v"])) * dt
        obstacle = math.dist(p[3:], q[3:])
        lower = min(lower, min(clearance[i], clearance[i+1]) - 0.5*(car+obstacle))
        distance += math.dist(p[1:3], q[1:3])
    check(lower > 0, "采样间净距下界不为正")
    near(distance, meta["distance_m"], 1e-4, "里程")

    state = "blocked" if case == "blocked" else "complete"
    check(rows[-1]["state"] == meta["status"] == state, "终止状态")
    for row in rows:
        if row["state"] in {"inspect", "yield", "blocked", "complete"}:
            check(float(row["v"]) == float(row["w"]) == 0, "停车时仍有运动指令")
    stop_rows = sum(r["state"] in {"yield", "blocked"} for r in rows)
    near(stop_rows * dt, meta["wait_s"], 1e-8, "等待时长")
    check((case == "empty") == (stop_rows == 0), "横穿、占道均应触发停车")
    goals = scene["waypoints"] if state == "complete" else []
    ids = [event["id"] for event in meta["inspections"]]
    check(ids == list(range(1, len(goals)+1)) and len(ids) == meta["waypoints_reached"], "到点顺序")
    for goal, event in zip(goals, meta["inspections"]):
        idx = round(event["time_s"] / dt)
        check(0 <= idx < len(points), "到点时间超出轨迹")
        near(points[idx][0], event["time_s"], 1e-7, "到点时刻")
        err = math.dist(points[idx][1:3], goal)
        near(err, event["position_error_m"], 1e-4, "到点误差")
        check(err <= 0.095 + 1e-7, "超出检查点接收半径")
    return len(rows), min(clearance), lower


def main(repo):
    data = repo / "试验结果"
    resources = repo / "程序源码/inspection_patrol/inspection_patrol"
    for map_id, (filename, prefix) in MAP_PATHS.items():
        scene = json.loads((resources / filename).read_text(encoding="utf-8"))
        for case, loc in CASES.items():
            folder = data / prefix / loc
            try:
                count, sampled, lower = verify(folder, scene, map_id, case)
            except (OSError, ValueError, KeyError) as exc:
                raise SystemExit(f"{folder}: {exc}") from exc
            print(f"{map_id}/{case}: {count} 帧，采样最小净距 {sampled:.6f} 米，"
                  f"采样间净距下界 {lower:.6f} 米")


if __name__ == "__main__":
    main(Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[1])
