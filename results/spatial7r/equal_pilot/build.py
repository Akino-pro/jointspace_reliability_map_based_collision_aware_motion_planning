"""A short full-pose task with a sphere obstructing the goal manifold."""
import json
from pathlib import Path
from time import perf_counter
import numpy as np
from scripts import spatial7R_model as arm
from scripts.spatial7R_iris import generate_regions
from scripts.spatial7R_validate_iris import validate

arm.select_robot("equal")
out=Path(__file__).parent
g=arm.GOAL_REFERENCE_CONFIGURATION
start=g+.32*(arm.START_CONFIGURATION-g)
goal=arm.pose(g)
branches,trace=arm.compute_ssms(goal,reference=g,attempts=32)
for q in sorted(branches[0],key=lambda x:np.linalg.norm(x-g)):
    center=np.mean(arm.kinematics(q)[3][9],axis=0)
    obs=[dict(type='sphere',center=center.tolist(),radius=.08)]
    if arm.validate_path([start,g],obs,link_radius=.13)[0]:
        break
else: raise ValueError('No clear seed corridor')
spec=dict(robot=arm.PARAMETERS,start=start.tolist(),reference=g.tolist(),goal=goal.tolist(),
          obstacles=obs,lock_probabilities=[1/7]*7,epsilon=.01,trace=trace)
p=out/'protocol.json'
if p.exists():assert json.loads(p.read_text())==spec
else:p.write_text(json.dumps(spec,indent=2))
cover=out/'raw.npz'
if cover.exists():raise FileExistsError(cover)
t=perf_counter()
regions,meta=generate_regions(cover,obs,[start,g,(start+g)/2],coverage_radius=.24,max_regions=3)
build=perf_counter()-t
r=validate(str(cover),5000,71213)
r.update(build_s=build,validation_s=perf_counter()-t-build)
print(r)
(out/'check.json').write_text(json.dumps(r,indent=2))
