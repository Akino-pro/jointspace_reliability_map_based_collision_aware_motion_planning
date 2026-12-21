"""Lock the best native objective before evaluating any new trajectories."""
from pathlib import Path
import sys, numpy as np
from scripts.spatial4R_equal import arm,read,METHODS,write_json,digest,replay
from scripts.spatial4R_pilot import inputs
from scripts.spatial4R_pilot_replay import certify

root=Path(__file__).parent
arm.select_robot("equal")
i=sys.argv[1]
base=root.parent/"equal_factor"/"replanned"/i
cfg,_,_,obs,start,goal=inputs(base)
pairs=("00","01","10","11")
folders={p:root/p/i for p in (*pairs,"wide")}
folders["00"]=base
data={p:read(f/"nominal.json") for p,f in folders.items()}
choices={}
for method in METHODS:
    rows={p:d["methods"][method] for p,d in data.items()}
    for p,m in rows.items():
        assert data[p]["cover_sha256"]==cfg["sha256"]
        assert m["graph_task_sha256"]==rows["00"]["graph_task_sha256"]
        assert m["hull_targets_sha256"]==rows["00"]["hull_targets_sha256"]
        assert m["success"] and m["cost_valid"] and m["graph_membership_valid"]
        x=np.array(m["waypoints"])
        assert certify(x,obs) and np.linalg.norm(x[0]-start)<1e-6 and np.linalg.norm(arm.position(x[-1])-goal)<1e-6
        for j,key in enumerate(("solver_settings","stage2_solver_settings")):
            s=m[key]
            assert s.get("rounding_seed",0)==(0 if p=="wide" else int(p[j]))
            assert (s["max_rounded_paths"],s["max_rounding_trials"])==((400,600) if p=="wide" else (100,150))
    for a,b in (("00","01"),("10","11")):
        assert rows[a]["stage1_region_route"]==rows[b]["stage1_region_route"]
        np.testing.assert_allclose(rows[a]["estimated_goal"],rows[b]["estimated_goal"],atol=1e-7,rtol=0)
    choices[method]=min(pairs,key=lambda p:rows[p]["cost"])
manifest=dict(best=choices,hashes={p:digest(f/"nominal.json") for p,f in folders.items()})
write_json(root/f"selection{i}.json",manifest)
print("selection",i,choices,flush=True)
for p in ("wide","01","10","11"):
    replay(folders[p],"online")
