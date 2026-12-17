"""独立世界时钟下的传感器中断试验：仿真推进不依赖传感器是否送达。"""

import argparse
import csv
import json
import math
import random
from pathlib import Path
from .core import (
    DT,
    RANGES,
    SCENE,
    TERMINAL,
    Controller,
    advance,
    angle,
    body_gap,
    dist,
    person,
    scan,
)

SEEDS = (11, 23, 37, 51, 79, 97)
SENSORS = {
    "clean": (0.0, 0.0, 0.0),
    "noise": (0.015, math.radians(1.0), 0.018),
    "gaps": (0.0, 0.0, 0.0),
    "mixed": (0.015, math.radians(1.0), 0.018),
}
FIELDS = "t x y yaw v w clearance state waypoint input_ok fault".split()


class SensorGate:
    def __init__(self, policy):
        if policy not in ("brake", "hold"):
            raise ValueError("未知失联策略")
        self.policy = policy
        self.ctrl = Controller()
        self.last = (0.0, 0.0)
        self.outage = False
        self.good = 0
        self.bad = 0
        self.restarts = 0
        self.aborted = False

    def tick(self, t, odom, laser):
        if self.aborted:
            return (0.0, 0.0), "sensor_abort", False
        valid = (
            odom is not None
            and laser is not None
            and len(laser) == len(RANGES)
            and all(math.isfinite(a) for a in odom)
            and all(math.isfinite(r) and 0 <= r <= 8.0 for r in laser)
        )
        if not valid:
            self.outage = True
            self.good = 0
            self.bad += 1
            if self.policy == "hold":
                return self.last, "hold_stale", False
            self.last = (0.0, 0.0)
            self.ctrl.v = 0.0
            self.aborted = self.bad >= 40
            return self.last, ("sensor_abort" if self.aborted else "sensor_stop"), False
        self.bad = 0
        if self.outage:
            self.good += 1
            if self.policy == "brake" and self.good < 2:
                return (0.0, 0.0), "checking", True
            self.outage = False
            self.restarts += 1
        self.last = self.ctrl.step(t, odom, laser)
        return self.last, self.ctrl.state, True


def input_fault(step, case):
    if case in ("gaps", "mixed"):
        if 6 <= step < 35:
            return "scan_missing"
        if 176 <= step < 182:
            return "odom_missing"
        if 317 <= step < 320:
            return "scan_nan"
    return ""


def run_trial(case, seed, policy, keep=False):
    rng = random.Random(seed)
    xy_sigma, yaw_sigma, range_sigma = SENSORS[case]
    pose = tuple(SCENE["start"])
    gate = SensorGate(policy)
    trace = []
    mind = math.inf
    travel = 0.0
    stale_steps = 0
    invalid_steps = 0
    max_drop_motion = 0.0
    drop_moving_distance = 0.0
    frozen_steps = 0
    terminal = "timeout"
    for step in range(1201):
        t = step * DT
        ob = person(t, "crossing")
        clearance = body_gap(*pose[:2], ob)
        mind = min(mind, clearance)
        # 两个策略按相同的时刻与种子取噪声；不把带噪估计写回世界真值。
        est = (
            pose[0] + rng.gauss(0.0, xy_sigma),
            pose[1] + rng.gauss(0.0, xy_sigma),
            angle(pose[2] + rng.gauss(0.0, yaw_sigma)),
        )
        ls = [
            max(0.0, min(8.0, r + rng.gauss(0.0, range_sigma))) for r in scan(pose, ob)
        ]
        fault = input_fault(step, case)
        if fault == "scan_missing":
            ls = None
        elif fault == "odom_missing":
            est = None
        elif fault == "scan_nan":
            ls[60] = math.nan
        wp = gate.ctrl.wp
        (v, w), state, valid = gate.tick(t, est, ls)
        if clearance < 0:
            state = "collision"
            v = w = 0.0
        if not valid:
            invalid_steps += 1
            if abs(v) > 1e-12 or abs(w) > 1e-12:
                stale_steps += 1
            else:
                frozen_steps += 1
        if keep:
            trace.append(
                [
                    round(t, 3),
                    *[round(a, 7) for a in pose],
                    round(v, 6),
                    round(w, 6),
                    round(clearance, 6),
                    state,
                    min(wp + 1, 4),
                    int(valid),
                    fault,
                ]
            )
        if state in TERMINAL or state == "sensor_abort":
            terminal = state
            break
        nxt = advance(pose, v, w)
        ds = dist(pose, nxt)
        travel += ds
        if not valid:
            drop_moving_distance += ds
        else:
            drop_moving_distance = 0.0
        max_drop_motion = max(max_drop_motion, drop_moving_distance)
        pose = nxt
    return {
        "case": case,
        "seed": seed,
        "policy": policy,
        "status": terminal,
        "duration_s": round(t, 3),
        "stations": len(gate.ctrl.arrivals),
        "distance_m": round(travel, 5),
        "min_clearance_m": round(mind, 5),
        "invalid_steps": invalid_steps,
        "invalid_nonzero_steps": stale_steps,
        "invalid_zero_steps": frozen_steps,
        "max_motion_during_one_outage_m": round(max_drop_motion, 5),
        "recoveries": gate.restarts,
    }, trace


def campaign(output, seeds=SEEDS):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    rows = []
    for case in SENSORS:
        for seed in seeds if case in ("noise", "mixed") else seeds[:1]:
            for policy in ("brake", "hold"):
                keep = case == "mixed" and seed == seeds[0]
                m, tr = run_trial(case, seed, policy, keep)
                rows.append(m)
                if keep:
                    with (
                        output
                        / (
                            {"brake": "失联停车轨迹.csv", "hold": "保留旧指令轨迹.csv"}[
                                policy
                            ]
                        )
                    ).open("w", newline="", encoding="utf8") as f:
                        w = csv.writer(f, lineterminator="\n")
                        w.writerow(FIELDS)
                        w.writerows(tr)
    with (output / "逐次指标.csv").open("w", newline="", encoding="utf8") as f:
        w = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    groups = []
    for case in SENSORS:
        for policy in ("brake", "hold"):
            z = [r for r in rows if r["case"] == case and r["policy"] == policy]
            groups.append(
                {
                    "case": case,
                    "policy": policy,
                    "n": len(z),
                    "completed": sum(r["status"] == "complete" for r in z),
                    "collisions": sum(r["status"] == "collision" for r in z),
                    "min_clearance_m": min(r["min_clearance_m"] for r in z),
                    "max_motion_during_one_outage_m": max(
                        r["max_motion_during_one_outage_m"] for r in z
                    ),
                    "max_invalid_nonzero_steps": max(
                        r["invalid_nonzero_steps"] for r in z
                    ),
                }
            )
    (output / "分组结果.json").write_text(
        json.dumps(groups, ensure_ascii=False, indent=2) + "\n", encoding="utf8"
    )
    return groups


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, default=Path("复现输出/感知中断"))
    args = p.parse_args()
    for z in campaign(args.output):
        print(z)


if __name__ == "__main__":
    main()
