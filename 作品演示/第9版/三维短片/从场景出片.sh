#!/usr/bin/env bash
# 参数1：私有工作缓存；参数2：独立成片输出目录。不会覆盖仓库里的影片。
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cache="$(realpath -m "${1:?请提供工作缓存目录}")"; out="$(realpath -m "${2:?请提供输出目录}")"
mkdir -p "$cache" "$out"; export PYTHONDONTWRITEBYTECODE=1 XDG_CACHE_HOME="$cache/程序缓存";mkdir -p "$XDG_CACHE_HOME"
blender -b "$here/第三拍迟到了.blend" -t 3 --python-exit-code 1 -P "$here/核对展台.py"
blender -b "$here/第三拍迟到了.blend" -t 3 --python-exit-code 1 -P "$here/渲染帧.py" -- "$cache/原始帧" all | tee "$cache/渲染记录.log"
frames="$(sed -n 's/^FRAME_DIR=//p' "$cache/渲染记录.log" | tail -1)"; test -d "$frames"
python3 "$here/图签.py" "$frames" "$out/第三拍迟到了.mp4"
ffmpeg -v error -y -i "$out/第三拍迟到了.mp4" -vf 'fps=3,scale=768:-2:flags=lanczos' -an -c:v libwebp_anim -quality 62 -loop 0 -threads 2 "$out/第三拍迟到了预览.webp"
ffprobe -v error -show_entries stream=index,codec_name,width,height,nb_frames,r_frame_rate -of json "$out/第三拍迟到了.mp4"
