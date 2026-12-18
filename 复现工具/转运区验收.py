"""调用离线巡检入口，校验三组完整轨迹，绘制横穿工况的线路图。"""
import argparse
import csv
import filecmp
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
PKG = ROOT / "程序源码/inspection_patrol"
REF = ROOT / "试验结果/转运区"
CASES = (("empty", "无横穿"), ("crossing", "巡检"), ("blocked", "持续占道"))


def plot(trace, target):
    scene = json.loads((PKG / "inspection_patrol/transfer.json").read_text(encoding="utf-8"))
    with trace.open(encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f))
    left, bottom, right, top = scene["bounds"]
    scale = 43
    def xy(x, y):
        return (60 + (x - left) * scale, 58 + (top - y) * scale)
    def label(x, y, text, **kwargs):
        attrs = ' '.join(f'{key}="{value}"' for key, value in kwargs.items())
        return f'<text x="{x:.1f}" y="{y:.1f}" {attrs}>{text}</text>'
    svg = [
        '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 554 526" role="img" aria-labelledby="title desc">',
        '<title id="title">转运区横穿工况的四点巡检轨迹</title>',
        '<desc id="desc">底盘从左下出发，在西侧通道让行，随后绕货架到四个检查点。</desc>',
        '<rect width="554" height="526" rx="10" fill="#fcfbf8"/>',
        '<g font-family="sans-serif" fill="#193637" font-size="13">',
        label(60,32,"转运区 · 四点巡检",style="font-size:22px;font-weight:bold"),
    ]
    sw, sh = (right-left)*scale, (top-bottom)*scale
    svg.append(f'<rect x="60" y="58" width="{sw:g}" height="{sh:g}" fill="white" stroke="#7d9092"/>')
    for x in range(int(left)+1, int(right)):
        xx, _ = xy(x,0); svg.append(f'<path d="M{xx:g} 58 v{sh:g}" stroke="#e6eced"/>')
    for y in range(int(bottom)+1, int(top)):
        _, yy = xy(0,y); svg.append(f'<path d="M60 {yy:g} h{sw:g}" stroke="#e6eced"/>')
    for i,(x1,y1,x2,y2) in enumerate(scene["shelves"],1):
        x,y = xy(x1,y2)
        svg.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{(x2-x1)*scale:.1f}" height="{(y2-y1)*scale:.1f}" fill="#d6dfe2" stroke="#91a2a8"/>')
        svg.append(label(x+8,y+23,f"货架 {i}",fill="#59696f"))
    coords = [xy(float(row["x"]),float(row["y"])) for row in rows]
    points = ' '.join(f'{u:.1f},{v:.1f}' for u,v in coords)
    svg.append(f'<polyline points="{points}" fill="none" stroke="#00796e" stroke-width="3" stroke-linejoin="round"/>')
    # 箭头标出行人的真实运动方向，长度取场景给出的起终点。
    (ox,oy),(ex,ey) = [xy(*p) for p in scene["crossing"]]
    svg.append(f'<path d="M{ox:.1f} {oy:.1f} L{ex:.1f} {ey:.1f}" stroke="#ba5522" stroke-width="3" stroke-dasharray="5 3"/>')
    svg.append(f'<path d="M{ex-6:.1f} {ey-4:.1f} l6 4 -6 4" stroke="#ba5522" fill="none" stroke-width="2"/>')
    x,y = xy(*scene["start"][:2])
    svg.append(f'<rect x="{x-4:.1f}" y="{y-4:.1f}" width="8" height="8" fill="#172c36"/>')
    svg.append(label(x-12,y+20,"起点"))
    for i,p in enumerate(scene["waypoints"],1):
        x,y = xy(*p)
        svg.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="9" fill="#00796e" stroke="white"/>')
        svg.append(label(x,y+4,str(i),style="font-weight:bold;text-anchor:middle;fill:white"))
    svg.extend([label(60,476,"绿线：底盘中心仿真轨迹　　虚线：行人横穿方向"),
                label(60,500,"每格 1 米 · 0.1 秒采样 · 车体与行人用圆盘，货架为矩形"),
                '</g></svg>'])
    target.write_text('\n'.join(svg)+'\n', encoding="utf-8")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--输出", type=Path, required=True)
    a = p.parse_args()
    if a.输出.resolve() == REF.resolve() or REF.resolve() in a.输出.resolve().parents:
        p.error("请另选输出目录，不要覆盖随仓库发布的轨迹。")
    env = dict(os.environ, PYTHONPATH=str(PKG))
    for case,name in CASES:
        d = a.输出 / name
        subprocess.run([sys.executable,"-m","inspection_patrol.core","--map","transfer",
                        "--case",case,"--output",str(d)],env=env,check=True)
        for file in ("指标.json","轨迹.csv"):
            if not filecmp.cmp(d/file, REF/name/file, shallow=False):
                raise SystemExit(f"{name}/{file} 与发布记录不同")
    out = a.输出 / "巡检路线.svg"
    plot(a.输出 / "巡检/轨迹.csv", out)
    print(f"三组离线指标和轨迹均已核对；线路图：{out}")


if __name__ == "__main__":
    main()
