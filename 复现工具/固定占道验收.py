"""从离线命令重算五组记录；若提供真实 ROS 运行目录，再对比同一批工况。"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
REF = ROOT / "试验结果/固定占道"
CASES = (
    ("转运区原策略", "transfer", "blocked", False),
    ("转运区绕行", "transfer", "blocked", True),
    ("窄口原策略", "gate", "blocked", False),
    ("窄口绕行", "gate", "blocked", True),
    ("窄口无占道", "gate", "empty", True),
)
NUM = {"x", "y", "yaw", "v", "w", "obstacle_x", "obstacle_y", "clearance"}


def compare_ros(local, remote):
    metrics = json.loads((remote/"指标.json").read_text(encoding="utf-8"))
    if metrics.pop("runtime", None) != "ROS 2 Humble / rclpy":
        raise ValueError(f"{remote} 不是双节点运行记录")
    if metrics != json.loads((local/"指标.json").read_text(encoding="utf-8")):
        raise ValueError(f"{remote} 的任务结果或重规划事件不同")
    with (local/"轨迹.csv").open(encoding="utf-8", newline="") as f, (remote/"轨迹.csv").open(encoding="utf-8", newline="") as g:
        a, b = csv.DictReader(f), csv.DictReader(g)
        if a.fieldnames != b.fieldnames:
            raise ValueError(f"{remote} 列名不同")
        x, y = list(a), list(b)
    if len(x) != len(y):
        raise ValueError(f"{remote} 轨迹长度不同")
    different = 0
    for i, (r, s) in enumerate(zip(x,y)):
        for k in r:
            if r[k] == s[k]:
                continue
            if k not in NUM or not math.isclose(float(r[k]), float(s[k]), rel_tol=0, abs_tol=1.01e-6):
                raise ValueError(f"{remote} 第 {i} 帧 {k} 不符： {r[k]} / {s[k]}")
            different += 1
    return different


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--输出", required=True, type=Path)
    p.add_argument("--双节点", type=Path, help="包含五个同名中文工况目录的 ROS 记录")
    a=p.parse_args()
    if a.输出.resolve() == REF or REF in a.输出.resolve().parents:
        p.error("请指定试验结果目录以外的输出位置")
    env = {**os.environ, "PYTHONPATH": str(ROOT / "程序源码/inspection_patrol")}
    for name, map_id, case, enable in CASES:
        dst = a.输出/name
        cmd = [sys.executable, "-m", "inspection_patrol.core", "--map", map_id,
               "--case", case, "--output", str(dst)]
        if enable:
            cmd.append("--replan-on-block")
        subprocess.run(cmd, env=env, check=True, stdout=subprocess.DEVNULL)
        for fname in ("轨迹.csv", "指标.json"):
            if (dst/fname).read_bytes() != (REF/name/fname).read_bytes():
                raise SystemExit(f"{name}/{fname} 与归档不同")
        print(f"{name}：离线轨迹与指标逐字节一致。")
        if a.双节点:
            n = compare_ros(dst, a.双节点/name)
            print(f"  ROS 状态、时间及目标点逐帧一致，允许精度范围内的数值差异 {n} 处。")


if __name__ == "__main__":
    main()
