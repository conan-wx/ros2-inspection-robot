"""核对随仓库交付的图纸包络、接线图、物料表和相对链接。标准库即可。"""
from pathlib import Path
import csv, re, xml.etree.ElementTree as ET
from math import isclose
root=Path(__file__).resolve().parent
expected={'底板': (340, 240), '雷达托板': (118, 118), '轮盘': (126, 126), '尾轮转接板': (50, 50)}
for name,(w,h) in expected.items():
    p=root/'机械'/(name+'.dxf')
    raw=p.read_text().splitlines()
    pairs=zip(raw[::2],raw[1::2])
    # OpenSCAD 的二维轮廓导出为 LINE 实体，其两端由 10/20、11/21 表示。
    ptsx=[]; ptsy=[]; line=False
    for code,value in pairs:
        n=int(code)
        if n==0: line=value.strip()=='LINE'
        elif line and n in (10,11): ptsx.append(float(value))
        elif line and n in (20,21): ptsy.append(float(value))
    assert len(ptsx)==len(ptsy)>3 and isclose(max(ptsx)-min(ptsx),w,abs_tol=.02) and isclose(max(ptsy)-min(ptsy),h,abs_tol=.02),p
    print(p.name,w,h,'mm')
for svg in root.rglob('*.svg'):
    t=ET.parse(svg).getroot()
    assert t.tag.endswith('svg') and t.get('viewBox')
with (root/'物料表.csv').open(encoding='utf-8',newline='') as f:
    rows=list(csv.reader(f))
assert len(set(r[0] for r in rows))==len(rows) and all(len(r)==6 for r in rows)
for r in rows[1:]:
    ref=r[-1]
    assert ref.startswith('https://') or (root/ref).is_file(),ref
for f in root.rglob('*.md'):
    for ref in re.findall(r'\]\(([^ )]+)\)',f.read_text()):
        if '://' not in ref: assert (f.parent/ref.split('#')[0]).exists(),(f,ref)
print('接线图能解析，物料编号不重复，本地文件链接齐全。')
