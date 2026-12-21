"""Vary only M4 epsilon on frozen expanded graphs."""
import sys,shutil
from pathlib import Path
import numpy as np
from unittest.mock import patch
from scripts import spatial4R_pilot as pilot
from scripts.spatial4R_equal import arm,read,write_json,digest
from scripts.spatial4R_pilot_replay import certify
root=Path(__file__).parent
arm.select_robot("equal")
i,e=sys.argv[1:]
assert e in ("05","10","20")
src=root.parent/"equal_factor"/"replanned"/i
folder=root/e/i
folder.mkdir(parents=True,exist_ok=True)
for f in ("cover.json","expanded.npz","coverage.json"):
    shutil.copyfile(src/f,folder/f)
cfg,_,_,obs,start,goal=pilot.inputs(folder)
base=read(src/"nominal.json")
geo=pilot.geometry(folder)
for k in ("geometry_sha256","target_sha256"):
    assert base["stats"][k]==geo[0][k]
costs={}
for pair in ("00","01","10","11"):
    f=folder/(pair+".json")
    with patch.object(pilot,"geometry",return_value=geo):
        pilot.solve(folder,methods=("connected",),epsilon=int(e)/100,
                    rounding_seeds=tuple(map(int,pair)),filename=f.name)
    data=read(f)
    assert data["cover_sha256"]==base["cover_sha256"]
    m=data["methods"]["connected"]
    assert m["success"] and m["cost_valid"] and m["graph_membership_valid"]
    path=np.array(m["waypoints"])
    assert certify(path,obs) and np.linalg.norm(path[0]-start)<1e-6 and np.linalg.norm(arm.position(path[-1])-goal)<1e-6
    ds=np.linalg.norm(np.diff(path,axis=0),axis=1)
    weights=[1+int(e)/100-geo[1][j].scores["connected"] for j in m["region_route"]]
    assert abs(ds@weights-m["cost"])<1e-6
    costs[pair]=m["cost"]
    print("verified",pair,m["cost"],m["length"],flush=True)
best=min(costs,key=costs.get)
write_json(folder/"selection.json",dict(best=best,costs=costs,hashes={p:digest(folder/(p+".json")) for p in costs}))
