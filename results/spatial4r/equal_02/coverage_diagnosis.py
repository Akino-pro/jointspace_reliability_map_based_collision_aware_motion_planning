"""Classify coverage failures on stored locks. No test states enter map construction."""
import json
from pathlib import Path
from collections import Counter
import numpy as np
from scripts.spatial4R_pilot import inputs,METHODS,write_json
from scripts.spatial4R_pilot_replay import certify
from scripts.summarize_planar3R_holdout import table

root = Path(__file__).parent
output = []
for i in range(4):
    folder = root/str(i)
    cfg,path,ps,obs,start,goal = inputs(folder)
    for mode in ("online","audit"):
        rows = json.loads((folder/(mode+".json")).read_text())["rows"]
        for m in (METHODS if mode=="online" else ["audit"]):
            counts = Counter()
            for r in rows:
                if r["method"]!=m:
                    continue
                t = r["trial"]
                if t["status"]!="no_path_in_iris_coverage":
                    counts[t["status"]]+=1
                    continue
                q = np.array(t["failure_configuration"])
                if not any(p.contains(q) for p in ps):
                    print(i,m,r["position"],r["joint"],min(float(np.max(p.A@q-p.b)) for p in ps))
                    counts["outside_start"]+=1
                    continue
                goals = np.array(t["collision_free_ik_solutions"])
                inside = [g for g in goals if any(p.contains(g) for p in ps)]
                counts["slice_gap" if inside else "goal_gap"]+=1
            output.append(dict(scene=i,method=m,**{k:counts[k] for k in ("success","ik_search_failed",
                "unreachable","all_found_goals_in_collision","goal_gap","slice_gap","outside_start")}))
            assert sum(v for k,v in output[-1].items() if k not in ("scene","method"))==(48 if mode=="audit" else 40)
table(root/"coverage_diagnosis.csv",output)
print(Counter({k:sum(r[k] for r in output if r["method"]!="audit") for k in list(output[0])[2:]}))
