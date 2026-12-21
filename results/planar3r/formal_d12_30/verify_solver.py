"""Paired solver diagnostic on archived pilot tasks only."""
from scripts.planar3R_formal import *
from scripts.planar3R_holdout import check, recover, validate
from scripts.planar3R_recovery_bridge_replay import describe
import sys

src=Path("results/planar3r/ablation_3r_d12_01")
s=read(src/"protocol.json")["scenes"][int(sys.argv[1])]
folder=src/s["scene"]
path=folder/"base.npz"
model=load_iris_checkpoint(path)[1]["model"]
old=read(folder/"result.json")["methods"]
rows=[]
with patch.object(LinearGCS,"solveGCS",fast_nominal):
    cache={}
    for name in METHODS:
        m=plan_two_stage(s["start"],s["goal"],s["obstacles"],checkpoint_path=path,
                         ablation_method=name,length_only=name=="length",union_hulls_only=True,
                         joint_reliabilities=JOINT_RELIABILITIES,geometry_cache=cache,require_goal_sample=True)
        ref=old[name]
        assert m["success"] and check(m["waypoints"],model)=="passed"
        assert all(m[k]==ref[k] for k in ("geometry_sha256","hull_targets_sha256","graph_task_sha256"))
        recover(m,path,s["goal"],.5,lambda:None,optimize_slice=True)
        for r in m["recovery"]:
            validate(r,model)
        rows.append(dict(method=name,old_s=ref["stage1_seconds"]+ref["stage2_seconds"],
                         new_s=m["stage1_seconds"]+m["stage2_seconds"],
                         old_length=ref["path_length"],new_length=float(np.linalg.norm(np.diff(m["waypoints"],axis=0),axis=1).sum()),
                         old_success=describe(ref["recovery"])["total"],new_success=describe(m["recovery"])["total"],
                         old_cost=ref["cost"],new_cost=m["cost"]))
write_json(Path(__file__).parent/(s["scene"]+"_diagnostic.json"),rows)
