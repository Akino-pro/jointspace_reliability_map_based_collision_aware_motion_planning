"""One-factor and joint budget checks on the frozen long M4 recoveries."""
import csv
import json
from pathlib import Path
import numpy as np
from scripts import spatial7R_model as arm
from scripts.spatial7R_post_failure_planner import plan_after_failure
from scripts.planar3R_holdout import digest

arm.select_robot('equal')
out=Path(__file__).resolve().parent
results=[]
details=[]
for i in range(5):
    base=out.parent/str(i)
    data=json.loads((base/'recovery.json').read_text())
    assert all(digest(base/f)==v for f,v in data['sources'].items())
    spec=json.loads((base/'protocol.json').read_text())
    goal=np.array(spec['goal'])
    rows=[r for r in data['rows'] if r['method']=='connected' and r['success'] and r['length']>1]
    assert len(rows)==[12,0,0,0,8][i]
    for r in rows:
        q=np.array(r['q'])
        for paths,trials,ik in [(400,600,24),(100,150,256),(400,600,256)]:
            d=plan_after_failure(q,r['joint'],goal,checkpoint_path=base/'raw.npz',
                                 max_paths=paths,max_trials=trials,ik_max_starts=ik)
            lower=None
            if d['success']:
                x=np.array(d['waypoints'])
                assert d['graph_membership_valid'] and arm.validate_path(x,spec['obstacles'],spacing=.001)[0]
                assert np.linalg.norm(arm.pose_residual(x[-1],goal))<1e-6 and np.linalg.norm(x[0]-q)<1e-6
                assert max(abs(x[:,r['joint']-1]-q[r['joint']-1]))<1e-7
                lower=min(np.linalg.norm(q-g['configuration']) for g in d['connected_goals'])
            results.append(dict(scene=i,position=r['index'],joint=r['joint'],original_rad=r['length'],
                ik_starts=ik,gcs_paths=paths,gcs_trials=trials,status=d['status'],length=d.get('path_length'),
                connected_goals=d.get('connected_goal_count'),min_direct_distance=lower,
                gap=d.get('quality',{}).get('relative_gap'),seconds=d['total_seconds']))
            details.append(dict(**results[-1],source=digest(base/'recovery.json'),q=r['q'],
                goals=d.get('connected_goals'),waypoints=d.get('waypoints')))
            print(len(results),results[-1],flush=True)
with (out/'budget.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=results[0],lineterminator='\n')
    w.writeheader()
    w.writerows(results)
(out/'paths.json').write_text(json.dumps(details,allow_nan=False))
