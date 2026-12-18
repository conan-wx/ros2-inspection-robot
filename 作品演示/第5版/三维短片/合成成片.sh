#!/usr/bin/env bash
# 调用：bash 合成成片.sh 原尺寸帧目录 临时输出目录 成片目录
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
frames="$1"; tmp="$2"; out="$3"
mkdir -p "$tmp" "$out"
python3 "$here/片头与图表.py" "$frames" "$tmp/字幕帧"
input=(-hide_banner -loglevel warning -y -framerate 24 -start_number 1 -i "$tmp/字幕帧/%04d.jpg" -vframes 600)
codec=(-an -pix_fmt yuv420p -c:v libx264 -preset fast -b:v 2550k -threads 5 -passlogfile "$tmp/编码")
ffmpeg "${input[@]}" "${codec[@]}" -pass 1 -f mp4 /dev/null
ffmpeg "${input[@]}" "${codec[@]}" -pass 2 -movflags +faststart "$out/绕过两排货架.mp4"
ffmpeg -hide_banner -loglevel warning -y -threads 2 -i "$out/绕过两排货架.mp4" \
    -vf "fps=10,scale=840:-2:flags=lanczos" -c:v libwebp_anim -quality 72 -loop 0 -an "$out/绕过两排货架预览.webp"
