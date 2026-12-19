#!/usr/bin/env bash
# 输出放在调用者指定的目录，不覆写登记的发布文件。
set -euo pipefail
if [[ $# -ne 2 ]]; then echo '用法：bash 渲染两片.sh 缓存目录 新成片目录' >&2; exit 2; fi
d="$(cd "$(dirname "$0")" && pwd)"
mkdir -p "$1" "$2"
cache="$(cd "$1" && pwd)"; out="$(cd "$2" && pwd)"
[[ "$out" != "$d" && "$out" != "$d/三维短片" && "$out" != "$d/原生仿真" ]] || { echo '请选择新目录'; exit 2; }
export OMP_NUM_THREADS=3 LP_NUM_THREADS=3
python3 "$d/原生仿真/双车回放.py" "$out/一拍和三拍.mp4"
# 已发布场景带有输入 CSV 指纹，除非重新建模，否则不容许更换输入。
blender -b "$d/三维短片/等三拍.blend" -t 3 --python-exit-code 1 -P "$d/三维短片/出帧.py" -- "$cache" $(seq 1 288) | tee "$out/出帧.log"
raw="$(sed -n 's/^V8_FRAME_DIR=//p' "$out/出帧.log" | tail -1)"; test -d "$raw"
python3 "$d/三维短片/图签.py" "$raw" "$out/等三拍.mp4"
for f in 等三拍 一拍和三拍; do
    ffmpeg -hide_banner -loglevel error -y -i "$out/$f.mp4" -an -vf 'fps=5,scale=768:432:flags=lanczos' -c:v libwebp_anim -quality "$([[ "$f" == 等三拍 ]] && echo 70 || echo 74)" -loop 0 "$out/${f}预览.webp"
done
