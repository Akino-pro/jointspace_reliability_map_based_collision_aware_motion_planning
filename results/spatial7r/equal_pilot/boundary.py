"""Recheck mismatches with extra IK starts and finer sampling on the same branches."""
from pathlib import Path
import json
import numpy as np
from scripts import spatial7R_model as arm
from scripts.planar3R_iris_regions import load_iris_checkpoint
from scripts.planar3R_ssm_interval_audit import overlaps,recovery_intervals
from scripts.spatial7R_post_failure_planner import plan_after_failure
arm.select_robot('equal')
root=Path(__file__).parent
spec=json.loads((root/'protocol.json').read_text())
rows=json.loads((root/'recovery.json').read_text())['rows']
p=root/'raw.npz'
ps,meta=load_iris_checkpoint(p,expected_dimension=7)
goal=np.array(spec['goal'])
b,_=arm.compute_ssms(goal,reference=spec['reference'],attempts=32)
edges=list(overlaps(ps))
fine=[arm.trace_ssm(x[0],goal,step=.0025,max_steps=16000) for x in b]
assert all(x is not None for x in fine)
r=recovery_intervals(fine,ps,{},edges,clip=True,free=lambda x:arm.collision_free(x,spec['obstacles']),step=.0025)
cases=[]
for t in rows:
    q=np.array(t['q'])
    j=t['joint']-1
    pred=any(x.contains(q) and any(lo-1e-8<=q[j]<=hi+1e-8 for lo,hi in r[j][k]) for k,x in enumerate(ps))
    if pred!=t['predicted'] or t['success']!=t['predicted']:
        v=plan_after_failure(q,j+1,goal,checkpoint_path=p,ik_max_starts=256,max_paths=100,max_trials=150)
        cases.append(dict(method=t['method'],index=t['index'],joint=j+1,coarse=t['predicted'],fine=pred,
                          original=t['success'],retry=v['status'],roots=len(v['ik_solutions'])))
        print(cases[-1])
(root/'boundary.json').write_text(json.dumps(cases,indent=2))
