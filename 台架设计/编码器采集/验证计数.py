from encoder import Counter
from pathlib import Path
import ast
f = Path(__file__).with_name('main.py')
src = f.read_text(); ast.parse(src)
assert 'Pin.OUT, value=0' in src and not any(k in src for k in ('PWM(','.on()', '.high()', '.value(1)'))
for forward, mult in (([1,3,2,0],1), ([2,3,1,0],-1)):
    q=Counter()
    for _ in range(480):
        for step in forward: q.feed(step)
    assert (q.count,q.invalid,q.last)==(1920*mult,0,0)
q=Counter()
for step in (0,3,3,0):q.feed(step)
assert q.invalid==2 and q.count==0
print('正向 1920；反向 -1920；两次非法跳变；源文件未发现拉高电机输出。')
