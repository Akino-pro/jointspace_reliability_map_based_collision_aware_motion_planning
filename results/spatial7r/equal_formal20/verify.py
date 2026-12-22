"""Independent arithmetic checks on saved nominal paths and interpolated failure states."""
import json,math
from pathlib import Path
from collections import Counter

root=Path(__file__).resolve().parent

def length(path):
    return math.fsum(math.dist(x,y) for x,y in zip(path,path[1:]))

def sample(path,index):
    remaining=length(path)*index/11
    for a,b in zip(path,path[1:]):
        dist=math.dist(a,b)
        if dist>0 and remaining<=dist:
            return [x+(y-x)*remaining/dist for x,y in zip(a,b)]
        remaining-=dist
    raise ValueError('Missing arc interval')

totals=Counter()
unique=set()
for p in root.glob('[0-9]*'):
    if not (p/'summary.json').exists():continue
    cfg=json.loads((p/'protocol.json').read_text())
    nominal=json.loads((p/'nominal.json').read_text())['methods']
    events=json.loads((p/'recovery.json').read_text())['rows']
    identity=json.dumps([cfg[k] for k in ['start','goal','obstacles']])
    assert identity not in unique
    unique.add(identity)
    for m,plan in nominal.items():
        if not plan['success']:
            totals['failed_plans']+=1
            assert not any(r['method']==m for r in events)
            continue
        totals['valid_plans']+=1
        path=plan['waypoints']
        assert math.dist(path[0],cfg['start'])<1e-6
        assert abs(length(path)-plan['length'])<1e-8
    for row in events:
        totals['locks']+=1
        q=row['q']
        j=row['joint']-1
        assert math.dist(q,sample(nominal[row['method']]['waypoints'],row['index']))<1e-8
        if row['success']:
            totals['recovered']+=1
            path=row['waypoints']
            assert math.dist(path[0],q)<1e-6 and max(abs(x[j]-q[j]) for x in path)<1e-7
            assert abs(length(path)-row['length'])<1e-8
assert totals['valid_plans']*70==totals['locks']
print(len(unique),totals)
