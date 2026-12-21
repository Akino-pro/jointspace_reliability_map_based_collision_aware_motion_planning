"""Cross-score selected peers and all 16 feasible routes on each held-out graph."""
from pathlib import Path
import sys
import numpy as np
from scripts.spatial4R_pilot import arm,geometry,METHODS,inputs,digest
from scripts.spatial4R_arc import read
from scripts.summarize_planar3R_holdout import table
root=Path(__file__).parent
arm.select_robot("equal")
i=sys.argv[1]
folder=root/"expanded"/i
stats,regions,*_=geometry(folder)
best=read(folder/"nominal.json")
assert stats["geometry_sha256"]==best["stats"]["geometry_sha256"]
assert stats["target_sha256"]==best["stats"]["target_sha256"]
rows=[]
for pair,h in best["sources"].items():
    f=folder/(pair+".json")
    assert digest(f)==h
    for method,m in read(f)["methods"].items():
        if not m["success"]: continue
        ds=np.linalg.norm(np.diff(m["waypoints"],axis=0),axis=1)
        scores=np.array([regions[j].scores["connected"] for j in m["region_route"]])
        c=float(ds@(1.01-scores))
        if method=="connected": assert abs(c-m["cost"])<1e-6
        rows.append(dict(scene=i,pair=pair,method=method,selected=int(best["selection"][method]==pair),
                         length=m["length"],cost=m["cost"],m4_cost=c,stage1_gap=m["stage1_quality"]["relative_gap"],
                         stage2_gap=m["quality"]["relative_gap"]))
table(folder/"cross.csv",rows)
for selected in (True,False):
    options=[r for r in rows if not selected or r["selected"]]
    peer=min(options,key=lambda r:r["m4_cost"])
    print(i,selected,peer["method"],peer["pair"],best["methods"]["connected"]["cost"]-peer["m4_cost"])
