"""Describe the length contribution of each matched event without excluding outliers."""
import csv,json
from pathlib import Path
from statistics import mean,median
out=Path(__file__).resolve().parent
events={}
for i in range(5):
    for r in json.loads((out.parent/str(i)/'recovery.json').read_text())['rows']:
        if r['success']:
            events.setdefault((i,r['index'],r['joint']),{})[r['method']]=r
rows=[]
for (i,k,j),event in events.items():
    if len(event)!=4:continue
    a,b=event['length'],event['connected']
    rows.append(dict(scene=i,position=k,joint=j,**{m:v['length'] for m,v in event.items()},
        M1_angle=a['q'][j-1],M4_angle=b['q'][j-1],delta=b['length']-a['length']))
assert len(rows)==303
rows.sort(key=lambda r:-r['delta'])
with (out/'paired.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
    w.writeheader()
    w.writerows(rows)
for m in ['length','kinematic','collision','connected']:
    x=[r[m] for r in rows]
    print(m,mean(x),median(x),sum(v>1 for v in x))
print('Top three share of net difference',sum(r['delta'] for r in rows[:3])/sum(r['delta'] for r in rows))
