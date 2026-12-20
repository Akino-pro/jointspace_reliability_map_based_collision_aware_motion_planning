"""Classify frozen NP locks by the first missing connection."""
import csv
import json
from collections import Counter
from pathlib import Path

import numpy as np

from scripts.planar3R_vcc_audit import covered, component, slice_regions, load_iris_checkpoint

root = Path(__file__).parent
with (root/"bottlenecks.csv").open("w",newline="") as f:
    writer=csv.writer(f)
    writer.writerow(["pilot","scene","backend","no_start","no_goal","different_3d_components",
                     "disconnected_after_lock","connected"])
    for version in ("07","08","09"):
        for p in sorted((root.parent/f"vcc_pilot_{version}").glob("*/*.npz")):
            regions,meta=load_iris_checkpoint(p)
            d=json.loads((root.parent/"np"/f"{p.stem}.json").read_text())
            counts=Counter()
            for m in d["methods"].values():
                for t in m["recovery"]:
                    if not t.get("collision_free_ik_solutions"):
                        continue
                    q=np.array(t["planning_chart_configuration"])
                    goals=np.array(t["collision_free_ik_solutions"])-t["angle_winding_offsets"]
                    j=t["failed_joint"]-1
                    sliced=slice_regions(regions,j+1,q[j])
                    sub=component(sliced,np.delete(q,j))
                    if not sub:
                        counts[0]+=1
                    elif not covered(sliced,np.delete(goals,j,axis=1)).any():
                        counts[1]+=1
                    elif not covered(component(regions,q),goals).any():
                        counts[2]+=1
                    elif not covered(sub,np.delete(goals,j,axis=1)).any():
                        counts[3]+=1
                    else:
                        counts[4]+=1
            row=json.loads((p.parent.parent/"audit"/f"{p.stem}_{p.parent.name}.json").read_text())["metrics"]
            assert counts[4]==row["connected_locks"] and sum(counts.values())==row["eligible_locks"]
            writer.writerow([version,p.stem,p.parent.name,*(counts[i] for i in range(5))])
