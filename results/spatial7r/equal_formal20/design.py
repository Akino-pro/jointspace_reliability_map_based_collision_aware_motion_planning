"""Geometry-only candidate design using projected goal extrema."""
import json,sys
from pathlib import Path
import numpy as np
from scripts import spatial7R_model as arm
from scripts.planar3R_holdout import digest
arm.select_robot('equal')
root=Path(__file__).resolve().parent
design=json.loads((root/'design.json').read_text())
i=int(sys.argv[1])
out=root/'base'/str(i)
rng=np.random.default_rng(design['seed']+i)
def generate():
    for attempt in range(10):
        g=arm.GOAL_REFERENCE_CONFIGURATION+rng.uniform(-.32,.32,7)
        g[0]+=rng.uniform(-1.25,.55)
        goal=arm.pose(g)
        bs,trace=arm.compute_ssms(goal,reference=g,attempts=32)
        if not bs or len(bs)>3 or sum(map(len,bs))>1550:continue
        cloud=np.vstack(bs)
        if np.max(abs(cloud))>3.13:continue
        choices=[]
        for axis in range(7):
            for idx in (cloud[:,axis].argmin(),cloud[:,axis].argmax()):
                q=cloud[idx]
                if not .012<abs(q[axis]-g[axis])<.22:continue
                choices.append((axis,q))
        rng.shuffle(choices)
        for axis,q in choices:
            delta=rng.uniform(-.16,.16,7)
            delta[axis]=np.sign(q[axis]-g[axis])*rng.uniform(.265,.36)
            start=g+delta
            for link in rng.permutation([3,5,7,9,11]):
                center=np.mean(arm.kinematics(q)[3][link],axis=0)
                obs=[dict(type='sphere',center=center.tolist(),radius=float(rng.choice([.075,.09,.105])))]
                if not arm.validate_path([start,g],obs,link_radius=.13)[0]:continue
                return dict(index=i,attempt=attempt,robot=arm.PARAMETERS,start=start.tolist(),
                    reference=g.tolist(),goal=goal.tolist(),obstacles=obs,axis=axis,link=int(link),
                    lock_probabilities=[1/7]*7,epsilon=.01,trace=trace,map_step=design['map_step'],
                    design_sha256=digest(root/'design.json'))
    return None
spec=generate()
if spec is None:
    (out/'excluded.txt').write_text('No suitable geometric candidate in 10 attempts')
else:
    (out/'protocol.json').write_text(json.dumps(spec,indent=2))
    (out/'pruning.json').write_text(json.dumps(design['pruning'],indent=2))
    print(i,spec['attempt'],spec['goal'],spec['trace'])
