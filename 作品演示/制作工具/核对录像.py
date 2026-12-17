"""核对录像所用轨迹和规格；需要 FFprobe。"""
import csv,hashlib,json,subprocess
from pathlib import Path
D=Path(__file__).resolve().parents[2]; out=D/'作品演示'
p=D/'试验结果/巡检/轨迹.csv'; sha=hashlib.sha256(p.read_bytes()).hexdigest()
if sha!='028cbc2b0a6f35be52dde73e9255e33688f66e7ad6104d8b0f1c2118eeb4ce97':
    raise SystemExit('轨迹与本版录像不一致，请重做渲染或换回对应的轨迹。')
rows=list(csv.DictReader(p.open()));times=[float(r['t']) for r in rows]
assert rows[-1]['state']=='complete' and times[-1]==52.7 and len(rows)==528
for name,n,fps in [('巡检仿真回放',634,'24/1'),('仓内巡检',480,'20/1')]:
    fn=out/(name+'.mp4')
    streams=json.loads(subprocess.check_output(['ffprobe','-v','error','-show_streams','-of','json',str(fn)]))['streams']
    assert len(streams)==1, f'{name} 含非视频轨道'
    r=streams[0]
    assert r['codec_type']=='video' and r['codec_name']=='h264' and r['width']==2560 and r['height']==1440 and r['r_frame_rate']==fps and int(r['nb_frames'])==n,(name,r)
    print(f'{name}：{r["width"]} × {r["height"]}，{n} 帧，{float(r["duration"]):.3f} 秒，SHA-256 {hashlib.sha256(fn.read_bytes()).hexdigest()}')
print('输入轨迹 SHA-256',sha)
