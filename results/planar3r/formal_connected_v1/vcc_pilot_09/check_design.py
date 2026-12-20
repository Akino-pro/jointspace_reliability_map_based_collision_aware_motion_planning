"""From the project root use python -m results.planar3r.formal_connected_v1.vcc_pilot_09.check_design."""
import csv
import json
from pathlib import Path

import numpy as np
from scripts.planar3R_lock_design import LockDesign
from scripts.planar3R_vcc_audit import component, covered, slice_regions, load_iris_checkpoint

root = Path(__file__).parent
rows = []
for p in sorted(root.glob("*/*.npz")):
    regions, meta = load_iris_checkpoint(p)
    samples = json.loads((root/(p.stem+"_design.json")).read_text())
    design = LockDesign(regions,samples)
    assert design.digest == meta["lock_design"]["sha256"]
    goal, connected = design.masks(range(len(regions)))
    old, _ = load_iris_checkpoint(root.parent/"vcc_pilot_07"/p.parent.name/p.name)
    old_goal, old_conn = LockDesign(old,samples).masks(range(len(old)))
    for i,r in enumerate(samples):
        q = np.array(r["q"])
        j = r["joint"]-1
        slices = slice_regions(regions,j+1,q[j])
        active_goals = np.delete(r["goals"],j,axis=1)
        reachable = component(slices,np.delete(q,j))
        assert covered(slices,active_goals).any()==goal[i],(p,i,"goal")
        assert covered(reachable,active_goals).any()==connected[i],(p,i,"connected")
    rows.append([p.stem,p.parent.name,len(samples),sum(old_goal),sum(goal),sum(old_conn),sum(connected)])
    print(rows[-1],flush=True)
with (root/"design.csv").open("w",newline="") as f:
    w=csv.writer(f)
    w.writerow(["scene","backend","locks","old_goal","new_goal","old_connected","new_connected"])
    w.writerows(rows)
