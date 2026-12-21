"""Check the five saved high-budget paths independently of the primary run."""
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from scripts.spatial4R_equal import inputs,read,write_json,digest,arm
from scripts.spatial4R_pilot_replay import recover,certify
from scripts.spatial4R_arc import interpolate,FRACTIONS,validate

root = Path(__file__).parent
for f in sorted(root.glob("?/*_check.json")):
    folder=f.parent
    cfg,path,ps,obs,start,goal=inputs(folder)
    n=read(folder/"nominal.json")
    d=read(f)
    assert all(d["stats"][k]==n["stats"][k] for k in ("geometry_sha256","target_sha256"))
    k,m=next(iter(d["methods"].items()))
    x=np.array(m["waypoints"])
    assert m["success"] and certify(x,obs) and np.linalg.norm(x[0]-start)<1e-6 and np.linalg.norm(arm.position(x[-1])-goal)<1e-6
    rows=[]
    for q in interpolate(x,FRACTIONS):
        for j in range(4):
            t=recover(q,j,goal,path,obs,direct=False)
            validate(t,q,j,goal,obs)
            rows.append(t)
    write_json(folder/(f.stem+"_replay.json"),dict(source=digest(f),rows=rows))
    print("CHECK",folder.name,k,m["length"],sum(t["success"] for t in rows))
