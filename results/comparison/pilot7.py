"""Geometry-only pilot using the existing full-pose benchmark."""
from pathlib import Path
from time import perf_counter
import json
from scripts import spatial7R_model as arm
from scripts.spatial7R_validate_iris import validate
from scripts.planar3R_iris_regions import load_iris_checkpoint
from unittest.mock import patch
import numpy as np
import sys
budget=int(sys.argv[1]) if len(sys.argv)>1 else 24
dest=Path(__file__).with_name(f'pilot7_{budget}.json' if budget!=24 else 'pilot7.json')
p='data/iris/spatial7R_60cm90deg_iris_regions.npz'
regions,meta=load_iris_checkpoint(p,expected_dimension=7)
obs=meta['model']['obstacles']
assert obs==arm.OBSTACLES
t=perf_counter()
r=validate(p,5000,86117)
r['validation_s']=perf_counter()-t
goal=arm.pose(arm.GOAL_REFERENCE_CONFIGURATION)
t=perf_counter()
branches,info=arm.compute_ssms(goal,reference=arm.GOAL_REFERENCE_CONFIGURATION,attempts=32)
safe=[q for branch in branches for q in branch[:-1] if arm.collision_free(q,obs)]
r.update(trace_and_filter_s=perf_counter()-t,trace=info,safe_samples=len(safe),
         covered=sum(any(x.contains(q) for x in regions) for q in safe),
         start_covered=any(x.contains(arm.START_CONFIGURATION) for x in regions))
with patch.object(arm,'JOINT_RELIABILITIES',np.full(7,6/7)):
    lookup=arm.reliability_lookup()
    assert all(len({round(v,10) for k,v in lookup.items() if len(k)==n})==1 for n in range(8))
    r['equal_lookup_only']=[lookup[frozenset(range(1,n+1))] for n in range(8)]
r['ik_max_starts']=budget
from scripts.planar3R_ssm_interval_audit import overlaps,recovery_intervals
from scripts.spatial7R_post_failure_planner import plan_after_failure
assert r['start_covered'] and not r['collisions']
t=perf_counter()
reach=recovery_intervals(branches,regions,{},list(overlaps(regions)),clip=True,
                         free=lambda q:arm.collision_free(q,obs),step=arm.SSM_TRACE_STEP)
r['connected_map_s']=perf_counter()-t
locks=[]
for idx,q in enumerate([arm.START_CONFIGURATION]+[x.to_drake().ChebyshevCenter() for x in regions]):
    assert arm.collision_free(q,obs)
    for j in range(7):
        pred=any(x.contains(q) and any(a-1e-8<=q[j]<=b+1e-8 for a,b in reach[j][k]) for k,x in enumerate(regions))
        v=plan_after_failure(q,j+1,goal,checkpoint_path=p,max_paths=100,max_trials=150,ik_max_starts=budget)
        if v['success']:
            assert v['collision_free'] and v['locked_joint_error']<1e-7
        locks.append(dict(point=idx,joint=j+1,predicted=pred,success=v['success'],status=v['status'],seconds=v['total_seconds']))
r.update(locks=locks,agreement=sum(t['predicted']==t['success'] for t in locks))
dest.write_text(json.dumps(r,indent=2,default=float))
print(r['agreement'],sum(t['success'] for t in locks))
