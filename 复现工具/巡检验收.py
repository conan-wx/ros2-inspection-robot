"""在新目录生成三组轨迹，核对随代码发布的指标。无需 ROS。"""

import argparse, json, csv, sys
from pathlib import Path

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "程序源码" / "inspection_patrol"))
from inspection_patrol.core import run, DTYPE


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--输出", type=Path, required=True)
    a = p.parse_args()
    for case, loc in [
        ("empty", "无横穿"),
        ("crossing", "巡检"),
        ("blocked", "持续占道"),
    ]:
        rs, m = run(case)
        d = a.输出 / loc
        d.mkdir(parents=True, exist_ok=True)
        with (d / "轨迹.csv").open("w", newline="", encoding="utf8") as f:
            w = csv.writer(f, lineterminator="\n")
            w.writerow(DTYPE)
            w.writerows(rs)
        (d / "指标.json").write_text(
            json.dumps(m, ensure_ascii=False, indent=2) + "\n", encoding="utf8"
        )
        ref = root / "试验结果" / loc / "指标.json"
        if m != json.loads(ref.read_text(encoding="utf8")):
            raise SystemExit(f"{loc}的指标与发布记录不同，请对照 {d}")
        print(
            f"{loc}：{m['status']}，{m['waypoints_reached']}/4 个点，{m['duration_s']} 秒，最小净距 {m['min_clearance_m']} 米"
        )


if __name__ == "__main__":
    main()
