"""Post-hoc diagnostic. Refine short SSM chords only near IRIS faces."""
from pathlib import Path
import json
import sys
import numpy as np
from scripts.spatial4R_pilot import inputs, arm, masks, write_json


def refine_faces(branch,ps,goal,depth=5):
    def subdivide(a,b,n):
        if not n or np.linalg.norm(a-b)>2*arm.SSM_TRACE_STEP:
            return [a]
        if not any(p.contains(a)!=p.contains(b) for p in ps):
            return [a]
        m = arm.refine_ik((a+b)*.5,goal)
        if m is None or max(np.linalg.norm(a-m),np.linalg.norm(m-b))>arm.SSM_TRACE_STEP:
            return [a]
        return subdivide(a,m,n-1)+subdivide(m,b,n-1)
    return np.array([x for a,b in zip(branch,branch[1:]) for x in subdivide(a,b,depth)]+[branch[-1]])


def check(folder):
    cfg,path,ps,obs,start,goal = inputs(folder)
    branches,_ = arm.compute_ssms(goal,reference=cfg["reference"])
    enriched = [refine_faces(b,ps,goal) for b in branches]
    _,_,reach = masks(ps,enriched,obs)
    out = dict(original=sum(map(len,branches)),refined=sum(map(len,enriched)))
    for mode in ("audit","online"):
        rows = json.loads((folder/(mode+".json")).read_text())["rows"]
        changes = []
        for i,r in enumerate(rows):
            j = r["joint"]-1
            t = r["trial"]
            q = t["failure_configuration"]
            pred = any(p.contains(q) and any(a-1e-8<=q[j]<=b+1e-8 for a,b in reach[j][k])
                       for k,p in enumerate(ps))
            if pred!=r["connected"]:
                changes.append(dict(index=i,old=r["connected"],new=pred,actual=t["success"]))
        out[mode] = dict(n=len(rows),changes=changes,
            old_mismatch=sum(r["connected"]!=r["trial"]["success"] for r in rows))
    write_json(folder/"boundary.json",out)
    print(folder,out["original"],out["refined"],len(out["online"]["changes"]))


if __name__=="__main__":
    check(Path(sys.argv[1]))
