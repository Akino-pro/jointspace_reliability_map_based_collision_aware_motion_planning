"""Re-evaluate every >1 rad M4 rescue, preserving its failure state and original cover."""
import json,csv
from pathlib import Path
import numpy as np
from scripts import spatial7R_model as arm
from scripts.spatial7R_post_failure_planner import plan_after_failure
from scripts.planar3R_holdout import digest
arm.select_robot('equal')
out=Path(__file__).resolve().parent
base=out.parent/'equal_refined/expanded'
data=json.loads((base/'recovery.json').read_text())
assert all(digest(base/f)==v for f,v in data['sources'].items())
spec=json.loads((base/'protocol.json').read_text())
goal=np.array(spec['goal'])
rows=[r for r in data['rows'] if r['method']=='connected' and r['success'] and r['length']>1]
assert len(rows)==14
results=[]
for r in rows:
    q=np.array(r['q'])
    for ik in [24,256]:
        d=plan_after_failure(q,r['joint'],goal,checkpoint_path=base/'raw.npz',
                             max_paths=400,max_trials=600,ik_max_starts=ik)
        lower=None
        if d['success']:
            x=np.array(d['waypoints'])
            assert arm.validate_path(x,spec['obstacles'],spacing=.001)[0]
            assert np.linalg.norm(arm.pose_residual(x[-1],goal))<1e-6 and np.linalg.norm(x[0]-q)<1e-6
            assert max(abs(x[:,r['joint']-1]-q[r['joint']-1]))<1e-7
            lower=min(np.linalg.norm(q-g['configuration']) for g in d['connected_goals'])
        results.append(dict(position=r['index'],joint=r['joint'],original_rad=r['length'],ik_starts=ik,
                   gcs_paths=400,gcs_trials=600,status=d['status'],length=d.get('path_length'),
                   connected_goals=d.get('connected_goal_count'),min_direct_distance=lower,
                   gap=d.get('quality',{}).get('relative_gap'),seconds=d['total_seconds']))
        print(results[-1])
        with (out/'long_paths.csv').open('w') as f:
            w=csv.DictWriter(f,fieldnames=results[0],lineterminator='\n')
            w.writeheader()
            w.writerows(results)
