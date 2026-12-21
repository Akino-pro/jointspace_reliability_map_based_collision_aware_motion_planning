import csv,json
from pathlib import Path
import numpy as np
from scripts.spatial4R_pilot_replay import arm, inputs, FRACTIONS, recover, certify
from scripts.spatial4R_arc import interpolate
arm.select_robot('equal')
out=Path(__file__).resolve().parent
for i in ('83','124'):
    row=next(csv.DictReader((out/f'paths_{i}.csv').open()))
    assert row['file'].startswith('extra_')
    cfg,path,ps,obs,start,goal=inputs(out.parent/'spatial4r/equal_formal_b/expanded'/i)
    m=json.loads((out/row['file']).read_text())['methods']['connected']
    trials=[]
    for f,q in zip(FRACTIONS,interpolate(np.array(m['waypoints']),np.array(FRACTIONS))):
        for j in range(4):
            t=recover(q,j,goal,path,obs)
            if t['success']:
                x=np.array(t['waypoints'])
                assert certify(x,obs) and np.linalg.norm(x[0]-q)<1e-6 and max(abs(x[:,j]-q[j]))<1e-8 and np.linalg.norm(arm.position(x[-1])-goal)<1e-6
            trials.append(dict(fraction=float(f),joint=j+1,success=t['success'],status=t['status'],length=t.get('path_length')))
    assert len(trials)==40
    (out/f'replay_{i}.json').write_text(json.dumps(dict(source=row,trials=trials),indent=2))
    print(i,sum(t['success'] for t in trials))
