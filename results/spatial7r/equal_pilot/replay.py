"""One lock per joint at ten interior arc positions on each certified path."""
import json
from pathlib import Path
import numpy as np
from scripts import spatial7R_model as arm
from scripts.spatial7R_post_failure_planner import plan_after_failure
from scripts.spatial7R_refinement import map_inputs
from scripts.planar3R_iris_regions import load_iris_checkpoint
from scripts.planar3R_ablation_maps import METHODS
from scripts.spatial4R_arc import interpolate
from scripts.planar3R_holdout import digest
arm.select_robot('equal')
import os
out=Path(os.environ.get("EQUAL7R_OUTPUT",Path(__file__).parent))
def read(f):return json.loads((out/f).read_text())
spec=read('protocol.json')
import sys
fixed='--fixed' in sys.argv
budget='--budget-m4' in sys.argv
nominal_path=out/'nominal.json'
if fixed:
    base=out.parent.parent/'equal_independent'/out.name
    original=json.loads((base/'protocol.json').read_text())
    assert all(spec[k]==original[k] for k in original)
    nominal_path=base/'nominal.json'
nom=json.loads(nominal_path.read_text())
assert nom['graph']==json.loads((nominal_path.parent/'geometry.json').read_text())['graph']
assert set(nom['methods'])==({'connected'} if budget else set(METHODS))
p=out/'raw.npz'
regions,meta=load_iris_checkpoint(p,expected_dimension=7)
assert spec['robot']==arm.PARAMETERS==meta['model']['dh']
goal=np.array(spec['goal'])
obs=spec['obstacles']
assert obs==meta['model']['obstacles']
branches,_=arm.compute_ssms(goal,reference=spec['reference'],attempts=32)
reach=map_inputs(regions,branches,goal,obs,spec.get('map_step',arm.SSM_TRACE_STEP))[1][2]
sources={f:digest(out/f) for f in ['raw.npz','protocol.json']}
sources['nominal.json']=digest(nominal_path)
dest=out/('fixed.json' if fixed else 'recovery.json')
report=read(dest.name) if dest.exists() else dict(sources=sources,rows=[])
assert report['sources']==sources
done={(r['method'],r['index'],r['joint']) for r in report['rows']}
for name,m in nom['methods'].items():
    if not m['success']:continue
    for k,q in enumerate(interpolate(np.asarray(m['waypoints']),np.arange(1,11)/11),1):
        for j in range(7):
            if (name,k,j+1) in done:continue
            pred=any(r.contains(q) and any(a-1e-8<=q[j]<=b+1e-8 for a,b in reach[j][i]) for i,r in enumerate(regions))
            v=plan_after_failure(q,j+1,goal,checkpoint_path=p,max_paths=100,max_trials=150,ik_max_starts=24)
            if v['success']:
                x=np.asarray(v['waypoints'])
                assert v['collision_free'] and arm.validate_path(x,obs,spacing=.001)[0]
                assert np.linalg.norm(x[0]-q)<1e-6 and max(abs(x[:,j]-q[j]))<1e-7
                assert np.linalg.norm(arm.pose_residual(x[-1],goal))<1e-6
            report['rows'].append(dict(method=name,index=k,joint=j+1,predicted=pred,
                success=v['success'],status=v['status'],q=q.tolist(),waypoints=v.get('waypoints'),
                length=v.get('path_length'),seconds=v['total_seconds']))
        temp=dest.with_suffix('.tmp')
        temp.write_text(json.dumps(report,allow_nan=False))
        temp.replace(dest)
        print(name,k,len(report['rows']))
