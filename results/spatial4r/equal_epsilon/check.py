"""Validate new plans on original locks and repeat selected plans on shifted locks."""
import sys
from pathlib import Path
import numpy as np
from scripts.spatial4R_arc import arm,read,write_json,digest,inputs,interpolate,validate,recover,GRIDS,METHODS
root=Path(__file__).parent
arm.select_robot("equal")
i,e=sys.argv[1:]
prior=root.parent/"equal_multistart"
src=root.parent/"equal_factor"/"replanned"/i
cfg,path,_,obs,start,goal=inputs(src)
def test(m,grid):
    rows=[]
    for q in interpolate(np.array(m["waypoints"]),GRIDS[grid]):
        for j in range(4):
            t=recover(q,j,goal,path,obs,direct=False)
            validate(t,q,j,goal,obs)
            rows.append(t)
    assert len(rows)==40
    return rows
if e=="01":
    sel=read(prior/f"selection{i}.json")
    results={}
    for name in METHODS:
        p=sel["best"][name]
        f=(src if p=="00" else prior/p/i)/"nominal.json"
        assert digest(f)==sel["hashes"][p] and read(f)["cover_sha256"]==cfg["sha256"]
        results[name]=dict(source=digest(f),shifted=test(read(f)["methods"][name],"shifted"))
    write_json(root/f"shift{i}.json",results)
else:
    folder=root/e/i
    sel=read(folder/"selection.json")
    results={}
    for pair,h in sel["hashes"].items():
        f=folder/(pair+".json")
        data=read(f)
        assert digest(f)==h and data["cover_sha256"]==cfg["sha256"] and data["epsilon"]==int(e)/100
        m=data["methods"]["connected"]
        results[pair]=dict(source=h,original=test(m,"original"))
        if pair==sel["best"]:
            results[pair]["shifted"]=test(m,"shifted")
    write_json(folder/"locks.json",results)
