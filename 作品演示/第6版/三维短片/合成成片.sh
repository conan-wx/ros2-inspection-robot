#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
frames="$1"; tmp="$2"; out="$3"
mkdir -p "$tmp" "$out"
python3 "$here/图签.py" "$frames" "$tmp/字幕帧"
input=(-hide_banner -loglevel error -y -framerate 15 -start_number 1 -i "$tmp/字幕帧/%04d.jpg" -frames:v 300)
codec=(-an -pix_fmt yuv420p -c:v libx264 -preset fast -b:v 2850k -threads 3 -passlogfile "$tmp/编码")
ffmpeg "${input[@]}" "${codec[@]}" -pass 1 -f mp4 /dev/null
ffmpeg "${input[@]}" "${codec[@]}" -pass 2 -movflags +faststart "$out/通道堵住以后.mp4"
ffmpeg -hide_banner -loglevel error -y -threads 2 -i "$out/通道堵住以后.mp4" \
    -vf 'fps=6,scale=760:-2:flags=lanczos' -c:v libwebp_anim -quality 65 -loop 0 -an "$out/通道堵住以后预览.webp"
