"""Cross-score all validated routes on the identical expanded graph."""
from pathlib import Path
import sys,csv
import numpy as np
from scripts.spatial4R_pilot import geometry,arm,METHODS,digest
from scripts.spatial4R_arc import read
arm.select_robot("equal")
root=Path(__file__).parent
i=sys.argv[1]
src=root/"replanned"/i
stats,regions,*_=geometry(src)
rows=[]
for label,folder in [("low",src),("high",root/"expanded_high"/i)]:
    nominal=read(folder/"nominal.json")
    trial=read(folder/"online.json")
    assert trial["source"]==digest(folder/"nominal.json") and len(trial["rows"])==160
    for key in ("geometry_sha256","target_sha256"):
        assert stats[key]==nominal["stats"][key]
    for name in METHODS:
        m=nominal["methods"][name]
        path=np.asarray(m["waypoints"])
        ds=np.linalg.norm(np.diff(path,axis=0),axis=1)
        rs=[regions[k] for k in m["region_route"]]
        assert len(rs)==len(ds) and m["graph_membership_valid"] and m["cost_valid"]
        vals={k:float(ds@np.array([1.01-p.scores[k] for p in rs])) for k in METHODS if k!="length"}
        assert abs(m["cost"]-vals.get(name,ds.sum()))<1e-6
        locks=[r for r in trial["rows"] if r["method"]==name]
        assert len(locks)==40
        rows.append(dict(scene=i,budget=label,method=name,length=m["length"],cost=m["cost"],
                         m4_cost=vals["connected"],success=sum(r["trial"]["success"] for r in locks),
                         predicted=sum(r["connected"] for r in locks),query_s=m["query_s"],
                         stage1_gap=m["stage1_quality"]["relative_gap"],stage2_gap=m["quality"]["relative_gap"]))
with (root/f"expanded_scores{i}.csv").open("w") as f:
    w=csv.DictWriter(f,fieldnames=rows[0].keys())
    w.writeheader()
    w.writerows(rows)
