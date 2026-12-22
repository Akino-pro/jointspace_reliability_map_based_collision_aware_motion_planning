"""Project each nested cover on the identical original 280 locks, without re-solving."""
import numpy as np
from pathlib import Path
from scripts import spatial7R_model as arm
from scripts.planar3R_iris_regions import load_iris_checkpoint
from scripts.planar3R_ssm_interval_audit import overlaps,recovery_intervals,propagate
import json,csv
root=Path(__file__).resolve().parent
base=root.parent/'equal_refined/expanded'
arm.select_robot('equal')
cfg=json.loads((base/'protocol.json').read_text())
locks=json.loads((base/'recovery.json').read_text())['rows']
goal=np.array(cfg['goal'])
bs,_=arm.compute_ssms(goal,reference=cfg['reference'],attempts=32)
bs=[arm.trace_ssm(b[0],goal,step=.0025,max_steps=16000) for b in bs]
ps,meta=load_iris_checkpoint(root/'70/raw.npz',expected_dimension=7)
seeds=recovery_intervals(bs,ps,{},[],clip=True,free=lambda x:arm.collision_free(x,cfg['obstacles']),step=.0025)
edges=list(overlaps(ps))
rows=[]
for label,n in [('control',4),('30',6),('50',8),('70',9)]:
    sub=[e for e in edges if max(e[:2])<n]
    reach=[propagate(seed[:n],sub,j) for j,seed in enumerate(seeds)]
    for r in locks:
        j=r['joint']-1
        q=np.array(r['q'])
        def match(intervals):
            return any(a-1e-8<=q[j]<=b+1e-8 for a,b in intervals)
        exists=any(match(s) for s in seeds[j][:n])
        pred=any(p.contains(q) and match(reach[j][i]) for i,p in enumerate(ps[:n]))
        if n==4:assert pred==r['predicted']==r['success']
        rows.append(dict(cover=label,method=r['method'],position=r['index'],joint=j+1,
                         original=r['success'],covered_goal=exists,connected=pred))
    print(label,[(k,sum(x[k] for x in rows[-280:])) for k in ['covered_goal','connected']])
with (root/'fixed_predictions.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=rows[0],lineterminator='\n')
    w.writeheader();w.writerows(rows)
