"""Check all candidate costs on the same graph and compare after lock evaluation."""
from pathlib import Path
import sys,csv,numpy as np
from scripts.spatial4R_pilot import geometry,arm,digest,METHODS
from scripts.spatial4R_arc import read
root=Path(__file__).parent
arm.select_robot("equal")
i=sys.argv[1]
src=root.parent/"equal_factor"
base=src/"replanned"/i
stats,regions,*_=geometry(base)
sel=read(root/f"selection{i}.json")
rows=[]
pairs=("00","01","10","11")
for label,folder in [("00",base),("large",src/"expanded_high"/i)]+[(p,root/p/i) for p in (*pairs[1:],"wide")]:
    data=read(folder/"nominal.json")
    replay=read(folder/"online.json")
    assert replay["source"]==digest(folder/"nominal.json") and not replay["direct_fallback"]
    if label!="large":
        assert sel["hashes"][label]==replay["source"]
    for k in ("geometry_sha256","target_sha256"):
        assert data["stats"][k]==stats[k]
    for name in METHODS:
        m=data["methods"][name]
        ds=np.linalg.norm(np.diff(m["waypoints"],axis=0),axis=1)
        rs=[regions[k] for k in m["region_route"]]
        assert len(rs)==len(ds)
        vals={k:float(ds@np.array([1.01-p.scores[k] for p in rs])) for k in METHODS if k!="length"}
        assert abs(m["cost"]-vals.get(name,ds.sum()))<1e-6
        locks=[r for r in replay["rows"] if r["method"]==name]
        assert len(locks)==len({(r["joint"],r["position"]) for r in locks})==40
        rows.append(dict(scene=i,method=name,run=label,selected=int(sel["best"][name]==label),
                         target=m["selected_hull_target"],stage1_cost=m["stage1_cost"],cost=m["cost"],
                         m4_cost=vals["connected"],success=sum(r["trial"]["success"] for r in locks),
                         length=m["length"],query_s=m["query_s"],setup_s=data["stats"]["setup_s"]))
with (root/f"rows{i}.csv").open("w") as f:
    w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n")
    w.writeheader()
    w.writerows(rows)
