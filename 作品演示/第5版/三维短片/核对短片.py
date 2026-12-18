"""核对主片帧数、时长、音轨与原尺寸渲染帧。"""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
from PIL import Image

p=argparse.ArgumentParser(description=__doc__)
p.add_argument("video", type=Path)
p.add_argument("--frames", type=Path)
a=p.parse_args()
report=json.loads(subprocess.check_output(["ffprobe","-v","error","-show_streams","-show_format","-of","json",str(a.video)]))
assert len(report["streams"]) == 1
v=report["streams"][0]
assert v["codec_type"] == "video" and v["codec_name"] == "h264"
assert (v["width"],v["height"],v["avg_frame_rate"],int(v["nb_frames"])) == (2560,1440,"24/1",600)
assert abs(float(v["duration"])-25.0) < 1e-5
if a.frames:
    seen=set()
    for i in range(1,601):
        fp=a.frames/f"{i:04d}.jpg"
        with Image.open(fp) as im:
            assert im.size == (2560,1440)
            im.verify()
        seen.add(hashlib.sha256(fp.read_bytes()).hexdigest())
    # 某些暂留镜头可能逐帧完全相同，但大部分画面须有各自 Blender 像素。
    assert len(seen) >= 590, f"{len(seen)} 个不同的原始渲染帧"
    print(f"原尺寸 Blender 帧：600 个，其中 {len(seen)} 帧内容不同")
print(f"主片：25 秒，600 帧，2560 × 1440，无音轨，{a.video.stat().st_size:,} 字节")
print("SHA-256",hashlib.sha256(a.video.read_bytes()).hexdigest())
