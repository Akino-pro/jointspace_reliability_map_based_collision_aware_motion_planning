"""Measure where selected M3/M4 trajectories encounter distinct weights."""
from pathlib import Path
import sys
import numpy as np
from scripts.spatial4R_pilot import arm,geometry,digest
from scripts.spatial4R_arc import read
from scripts.summarize_planar3R_holdout import table
arm.select_robot("equal")
root=Path(__file__).parent
g,i=sys.argv[1:]
src={"dev":root.parent/"equal_factor"/"replanned","old":root.parent/"equal_holdout"/"expanded","reserve":root/"expanded"}[g]/i
s=read(root/f"{g}{i}.json")
assert s["eligible"] and s["cover"]==digest(src/"expanded.npz")
stats,regions,*_=geometry(src)
assert s["graph"]==stats["geometry_sha256"] and s["targets"]==stats["target_sha256"]
rows=[]
for method in ("collision","connected"):
    if g=="dev":
        prev=root.parent/"equal_multistart"
        sel=read(prev/f"selection{i}.json")
        pair=sel["best"][method]
        file=(src if pair=="00" else prev/pair/i)/"nominal.json"
        assert digest(file)==sel["hashes"][pair]
    else:
        file=src/"nominal.json"
    d=read(file)
    assert d["stats"]["geometry_sha256"]==s["graph"] and d["cover_sha256"]==s["cover"]
    m=d["methods"][method]
    ds=np.linalg.norm(np.diff(m["waypoints"],axis=0),axis=1)
    rs=[regions[j].scores for j in m["region_route"]]
    native=ds@np.array([1.01-r[method] for r in rs])
    assert abs(native-m["cost"])<1e-6
    gaps=np.array([abs(r["collision"]-r["connected"]) for r in rs])
    rows.append(dict(group=g,scene=i,method=method,length=ds.sum(),difference_rad=ds[gaps>1e-9].sum(),
                     fraction=ds[gaps>1e-9].sum()/ds.sum(),cost_difference=ds@gaps))
table(root/f"route_{g}{i}.csv",rows)
print(rows)
