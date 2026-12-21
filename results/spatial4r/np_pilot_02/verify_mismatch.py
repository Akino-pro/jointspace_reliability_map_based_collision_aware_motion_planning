"""Repeat any slice disagreement even when direct recovery succeeded."""
import json
from pathlib import Path
from unittest.mock import patch
import numpy as np
from scripts.spatial4R_pilot import inputs,LinearGCS,tuned,plan_after_failure,write_json,arm
from scripts.spatial4R_pilot_replay import certify

root = Path(__file__).parent
checks = []
for i in range(4):
    folder = root/str(i)
    cfg,path,ps,obs,start,goal = inputs(folder)
    for n,r in enumerate(json.loads((folder/"online.json").read_text())["rows"]):
        t = r["trial"]
        if t["slice_success"]==r["connected"]:
            continue
        q = np.array(t["failure_configuration"])
        j = r["joint"]-1
        with patch.object(LinearGCS,"solveGCS",tuned):
            result = plan_after_failure(q,j+1,goal,checkpoint_path=path,ik_max_starts=256,
                                        max_paths=100,max_trials=150)
        if result["success"]:
            x = np.array(result["waypoints"])
            assert np.linalg.norm(x[0]-q)<1e-6 and np.max(np.abs(x[:,j]-q[j]))<1e-8
            assert np.linalg.norm(arm.position(x[-1])-goal)<1e-6 and certify(x,obs)
        checks.append(dict(scene=i,index=n,trial=result))
write_json(root/"mismatches_256.json",checks)
