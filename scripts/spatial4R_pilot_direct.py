"""Counterfactual direct recovery without requiring IRIS containment."""
import json
from pathlib import Path
import sys
from time import perf_counter
import numpy as np
from scripts.spatial4R_pilot import inputs,arm,write_json,digest
from scripts.spatial4R_pilot_replay import certify


def diagnose(folder):
    cfg,path,ps,obs,start,goal = inputs(folder)
    source = folder/"online.json"
    checks = []
    for i,r in enumerate(json.loads(source.read_text())["rows"]):
        t = r["trial"]
        if t["status"]!="no_path_in_iris_coverage":
            continue
        q = np.array(t["failure_configuration"])
        candidates = np.array(t["collision_free_ik_solutions"])
        began = perf_counter()
        result = dict(index=i,method=r["method"],joint=r["joint"],success=False,
            covered_goal=any(p.contains(g) for p in ps for g in candidates))
        for g in sorted(candidates,key=lambda x:np.linalg.norm(x-q)):
            if abs(g[r["joint"]-1]-q[r["joint"]-1])>1e-8 or np.linalg.norm(arm.position(g)-goal)>1e-6:
                raise ValueError("Invalid locked goal")
            if certify([q,g],obs):
                result.update(success=True,waypoints=[q.tolist(),g.tolist()])
                break
        result["seconds"] = perf_counter()-began
        checks.append(result)
    print(folder,len(checks),sum(t["covered_goal"] for t in checks),sum(t["success"] for t in checks))
    write_json(folder/"direct.json",dict(source=digest(source),checks=checks))


if __name__=="__main__":
    for i in range(4):
        diagnose(Path(sys.argv[1])/str(i))
