"""Evaluate both connected masks on frozen replay states without selecting new paths."""
import csv, json
from pathlib import Path
import numpy as np
from scripts import spatial7R_model as arm
from scripts.planar3R_iris_regions import load_iris_checkpoint
from scripts.planar3R_ssm_interval_audit import overlaps, recovery_intervals
arm.select_robot('equal')
root=Path(__file__).resolve().parent
spec=json.loads((root/'protocol.json').read_text())
ps,meta=load_iris_checkpoint(root/'raw.npz',expected_dimension=7)
assert spec['robot']==arm.PARAMETERS==meta['model']['dh']
goal=np.array(spec['goal'])
branches,_=arm.compute_ssms(goal,reference=spec['reference'],attempts=32)
edges=list(overlaps(ps))
fine=[arm.trace_ssm(x[0],goal,step=.0025,max_steps=16000) for x in branches]
assert all(x is not None for x in fine)
def mask(trace, step):
    return recovery_intervals(trace,ps,{},edges,clip=True,
            free=lambda q:arm.collision_free(q,spec['obstacles']),step=step)
coarse=mask(branches,.025)
refined=mask(fine,.0025)
def predict(q,j,reach):
    return any(p.contains(q) and any(a-1e-8<=q[j]<=b+1e-8 for a,b in reach[j][k])
               for k,p in enumerate(ps))
rows=[]
for folder in [root]+sorted(p.parent for p in root.glob('*/pruning.json')):
    results=json.loads((folder/'recovery.json').read_text())['rows']
    for t in results:
        q=np.array(t['q'])
        j=t['joint']-1
        assert predict(q,j,coarse)==t['predicted']
        rows.append(dict(variant=folder.name if folder!=root else 'baseline',method=t['method'],
                         joint=j+1,index=t['index'],coarse=t['predicted'],fine=predict(q,j,refined),
                         observed=t['success'],status=t['status']))
with (root/'fixed_path_predictions.csv').open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=rows[0],lineterminator='\n')
    w.writeheader()
    w.writerows(rows)
print('Replay rows',len(rows),'coarse and fine mismatches',
      [sum(x[step]!=x['observed'] for x in rows) for step in ['coarse','fine']])
