#!/usr/bin/env bash
# 只将新结果写入指定的离线缓存和输出目录。
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cache="$(realpath -m "${1:?请给缓存目录}")"; out="$(realpath -m "${2:?请给输出目录}")"
mkdir -p "$cache" "$out";export XDG_CACHE_HOME="$cache/程序缓存" PYTHONDONTWRITEBYTECODE=1;mkdir -p "$XDG_CACHE_HOME"
blender -b "$here/到点还得对准.blend" -t 3 --python-exit-code 1 -P "$here/核对工位.py"
blender -b "$here/到点还得对准.blend" -t 3 --python-exit-code 1 -P "$here/原幅出帧.py" -- "$cache/原始幅" all | tee "$cache/渲染.log"
frames="$(sed -n 's/^FRAME_DIR=//p' "$cache/渲染.log" | tail -1)";test -d "$frames"
python3 "$here/图签与编码.py" "$frames" "$out/到点还得对准.mp4"
ffmpeg -v error -y -i "$out/到点还得对准.mp4" -vf 'fps=3,scale=768:-2:flags=lanczos' -an -c:v libwebp_anim -quality 64 -loop 0 -threads 2 "$out/到点还得对准预览.webp"
ffprobe -v error -show_entries stream=index,codec_name,width,height,r_frame_rate,nb_frames -of json "$out/到点还得对准.mp4"
