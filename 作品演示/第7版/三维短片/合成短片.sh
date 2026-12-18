#!/usr/bin/env bash
set -euo pipefail
d="$(cd "$(dirname "$0")" && pwd)"
raw="$1"; work="$2"; out="$3"; mkdir -p "$work" "$out"
blender -b "$d/旁路也被堵住以后.blend" -t 2 --python-exit-code 1 -P "$d/场景投影.py" -- "$work/投影.json"
python3 "$d/随车图签.py" "$raw" "$work/投影.json" "$work/图签帧"
ffmpeg -hide_banner -loglevel error -y -framerate 15 -i "$work/图签帧/%04d.jpg" -frames:v 270 -c:v libx264 -preset fast -threads 3 -crf 19 -pix_fmt yuv420p -an -movflags +faststart "$out/旁路也被堵住以后.mp4"
ffmpeg -hide_banner -loglevel error -y -i "$out/旁路也被堵住以后.mp4" -vf 'fps=6,scale=768:-2:flags=lanczos' -an -c:v libwebp_anim -quality 66 -loop 0 "$out/旁路也被堵住以后预览.webp"
