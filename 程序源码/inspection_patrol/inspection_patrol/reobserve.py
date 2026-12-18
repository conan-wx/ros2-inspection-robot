"""固定地点的量测回放：一件货三次进出车头判定区，不把视角变化当第二件货。"""
import argparse
import csv
import json
import math
from pathlib import Path
from .core import DT, RANGES, load_scene, nav_map, scan
from .detour import BlockReplanner, observed_box


def replay():
    scene = load_scene("junction")
    planner = BlockReplanner(2)
    static = nav_map(scene)
    out = []
    # 五段固定朝向，各取完整扫描；段间不做动力学插值，不代表实际滚动车辆。
    # 中间两段转身，障碍仍在场地内，只是离开了车头的停车走廊。
    headings = [(23, 90), (10, -90), (24, 98), (10, -90), (24, 82)]
    for count, heading in headings:
        pose = (3.0, 2.05, math.radians(heading))
        scan_r = scan(pose, (3., 3.), scene)
        for _ in range(count):
            t = round(len(out) * DT, 1)
            box = observed_box(pose, scan_r, RANGES, static)
            path = planner.sample(t, pose, scan_r, RANGES, static, 0, static["waypoints"][0])
            out.append((t, pose[0], pose[1], heading, int(box is not None),
                        *(box or ("",)*4), int(path is not None), len(planner.events)))
    windows = []
    for row in out:
        if row[4]:
            if windows and round(row[0] - windows[-1][1], 1) == DT:
                windows[-1][1] = row[0]
            else:
                windows.append([row[0], row[0]])
    return out, dict(scans=len(out), duration_s=out[-1][0], sample_dt_s=DT,
                     visible_windows_s=windows, replans=planner.events)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    folder = parser.parse_args().output
    folder.mkdir(parents=True, exist_ok=True)
    rows, report = replay()
    with (folder/"观测.csv").open("w", encoding="utf-8", newline="") as fp:
        writer = csv.writer(fp, lineterminator="\n")
        writer.writerow(("t","x","y","heading_deg","visible_in_corridor","box_left","box_bottom",
                         "box_right","box_top","new_path","attempts"))
        writer.writerows(rows)
    (folder/"指标.json").write_text(json.dumps(report, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False))


if __name__ == "__main__":
    main()
