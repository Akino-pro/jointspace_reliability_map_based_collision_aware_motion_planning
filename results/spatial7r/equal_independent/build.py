import json,os
from pathlib import Path
from time import perf_counter
import numpy as np
from scripts import spatial7R_model as arm
from scripts.spatial7R_iris import generate_regions
from scripts.spatial7R_validate_iris import validate
from scripts.planar3R_ssm_interval_audit import overlaps
arm.select_robot('equal')
out=Path(os.environ['EQUAL7R_OUTPUT'])
cfg=json.loads((out/'protocol.json').read_text())
start,g=map(np.array,[cfg['start'],cfg['reference']])
path=out/'raw.npz'
if path.exists():raise FileExistsError(path)
t=perf_counter()
ps,_=generate_regions(path,cfg['obstacles'],[start,g,(start+g)/2],coverage_radius=.24,max_regions=3)
build=perf_counter()-t
r=validate(str(path),5000,74500+cfg['index'])
r.update(build_s=build,validation_s=perf_counter()-t-build)
print(r)
(out/'check.json').write_text(json.dumps(r,indent=2))
if r['collisions'] or not all(any(p.contains(q) for p in ps) for q in [start,g]):
    (out/'excluded.txt').write_text('Collision or missing endpoint')
