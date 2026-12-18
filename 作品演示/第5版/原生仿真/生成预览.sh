#!/usr/bin/env bash
# 首页小图只呈现三个片段；下载的 MP4 保留全部录像画面。
set -euo pipefail
if [ "$#" -ne 2 ]; then
    printf '用法：生成预览.sh 原生录像.mp4 网页预览.webp\n' >&2
    exit 2
fi
ffmpeg -v error -y -i "$1" -filter_complex \
  '[0:v]split=3[a][b][c];[a]trim=start=0.8:end=3.8,setpts=PTS-STARTPTS[a];[b]trim=start=17:end=21,setpts=PTS-STARTPTS[b];[c]trim=start=34.9:end=37.8,setpts=PTS-STARTPTS[c];[a][b][c]concat=n=3:v=1:a=0,fps=8,scale=800:-2:flags=lanczos' \
  -an -loop 0 -c:v libwebp_anim -compression_level 4 -quality 76 "$2"
