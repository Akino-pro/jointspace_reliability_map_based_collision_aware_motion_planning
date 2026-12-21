"""Re-score certified paths on the frozen graph. Diagnostic only."""
from pathlib import Path
import csv,sys,json
from unittest.mock import patch
import numpy as np
from scripts import spatial4R_pilot as pilot, planar3R_two_stage_gcs_planner as planner
from scripts.spatial4R_pilot_replay import certify
from scripts.spatial4R_equal import arm
arm.select_robot("equal")
out=Path(__file__).resolve().parent
i=sys.argv[1]
assert i in ('83','124')
folder=out.parent/'spatial4r/equal_formal_b/expanded'/i
geo=pilot.geometry(folder)
cfg,path,ps,obs,start,goal=pilot.inputs(folder)
original=planner.solve_target_sets
def validated(*args,**kwargs):
    return original(*args,**dict(kwargs,validate_rounded=True))
def report():
    rows=[]
    for f in sorted(folder.glob('*[01][01].json'))+sorted(out.glob(f'extra_{i}_*.json')):
        d=json.loads(f.read_text())
        assert d['cover_sha256']==cfg['sha256'] and d['epsilon']==.01
        for k in ['geometry_sha256','target_sha256']: assert d['stats'][k]==geo[0][k]
        for name,m in d['methods'].items():
            if not m['success']: continue
            x=np.array(m['waypoints'])
            assert m['graph_membership_valid'] and m['cost_valid'] and certify(x,obs)
            assert np.linalg.norm(x[0]-start)<1e-6 and np.linalg.norm(arm.position(x[-1])-goal)<1e-6
            ds=np.linalg.norm(np.diff(x,axis=0),axis=1)
            def score(n):return ds@np.array([1.01-geo[1][r].scores[n] for r in m['region_route']])
            assert abs((ds.sum() if name=='length' else score(name))-m['cost'])<1e-6
            rows.append(dict(file=f.name,length=ds.sum(),M4_cost=score('connected')))
    with (out/f'paths_{i}.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(sorted(rows,key=lambda r:r['M4_cost']))
report()
for seed in (2,3):
    dest=out/f'extra_{i}_{seed}.json'
    if not dest.exists():
        with patch.object(pilot,'geometry',return_value=geo),patch.object(planner,'solve_target_sets',validated):
            pilot.solve(folder,methods=('connected',),budget=(400,600),filename=dest,rounding_seeds=(seed,seed))
    report()
