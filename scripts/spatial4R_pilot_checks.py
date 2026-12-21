"""Measure local vs full chart coverage and retest unresolved locks at full IK budget."""
import json
from pathlib import Path
import sys
from unittest.mock import patch
import numpy as np
from scripts.spatial4R_pilot import (arm,inputs,LinearGCS,tuned,plan_after_failure,write_json,digest)
from scripts.spatial4R_pilot_replay import certify
from scripts.spatial4R_pilot_cover import task


def coverage(folder):
    cfg,path,ps,obs,start,goal = inputs(folder)
    rng = np.random.default_rng(77880+cfg["index"])
    seeds = np.asarray(cfg["seeds"]) if "seeds" in cfg else task(cfg["index"])[0]
    out = {}
    for name,lo,hi in (("global",[-np.pi]*4,[np.pi]*4),
                       ("local",seeds.min(axis=0)-.9,seeds.max(axis=0)+.9)):
        q = rng.uniform(lo,hi,(20000,4))
        free = np.array([arm.collision_free(x,obs) for x in q])
        inside = np.any([np.all(q@p.A.T<=p.b,axis=1) for p in ps],axis=0)
        out[name] = dict(low=list(lo),high=list(hi),samples=len(q),free=int(free.sum()),
                         covered=int((free&inside).sum()),bad=int((~free&inside).sum()))
    write_json(folder/"coverage.json",out)
    if any(v["bad"] for v in out.values()):
        raise ValueError("Collision inside pilot cover")


def retest(folder,mode):
    cfg,path,ps,obs,start,goal = inputs(folder)
    src = folder/(mode+".json")
    rows = json.loads(src.read_text())["rows"]
    results = []
    for i,r in enumerate(rows):
        t = r["trial"]
        if t["success"] or t["status"]=="unreachable":
            continue
        q = np.array(t["failure_configuration"])
        with patch.object(LinearGCS,"solveGCS",tuned):
            u = plan_after_failure(q,r["joint"],goal,checkpoint_path=path,ik_max_starts=256,
                                   max_paths=100,max_trials=150)
        if u["success"] and not certify(np.array(u["waypoints"]),obs):
            raise ValueError("Uncertified retest")
        results.append(dict(index=i,trial=u))
    print(mode,len(results),sum(d["trial"]["success"] for d in results))
    write_json(folder/(mode+"_256.json"),dict(source=digest(src),rows=results))


if __name__=="__main__":
    folder = Path(sys.argv[1])
    if sys.argv[2]=="coverage":
        coverage(folder)
    else:
        retest(folder,sys.argv[2])
