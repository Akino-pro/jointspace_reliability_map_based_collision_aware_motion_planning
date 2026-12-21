"""Eligibility uses only the reachable graph, before reading online outcomes."""
import sys
from itertools import combinations
from pathlib import Path
import numpy as np
from scripts.spatial4R_pilot import arm,geometry,METHODS,digest,write_json
arm.select_robot("equal")
root=Path(__file__).parent
group,i=sys.argv[1:]
folder={"dev":root.parent/"equal_factor"/"replanned","old":root.parent/"equal_holdout"/"expanded","new":root/"expanded"}[group]/i
stats,regions,*_=geometry(folder)
w={k:np.array([1.01-p.scores[k] for p in regions]) for k in METHODS[1:]}
pairs={a+"_"+b:int(np.count_nonzero(np.abs(w[a]-w[b])>1e-9)) for a,b in combinations(w,2)}
data=dict(group=group,index=int(i),cover=digest(folder/"expanded.npz"),graph=stats["geometry_sha256"],
          targets=stats["target_sha256"],nodes=len(regions),counts=pairs,eligible=all(pairs.values()))
print("SCREEN",data,flush=True)
write_json(root/f"{group}{i}.json",data)
