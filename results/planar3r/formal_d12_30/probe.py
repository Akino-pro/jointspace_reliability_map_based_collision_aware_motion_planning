from scripts.planar3R_holdout import *
from scripts.planar3R_obstacle_rerun import ORIGINAL_SOLVE
from scripts.planar3R_ablation_maps import METHODS
import resource

def direct(self,rounding,preprocessing,verbose):
    self.retain_rounded_results=False
    return solve_with_shared_tolerance(self,rounding,False,verbose)

o=Path("results/planar3r/ablation_3r_d12_01")
with patch.object(LinearGCS,"solveGCS",direct):
    for s in json.loads((o/"protocol.json").read_text())["scenes"][:1]:
        cache={}
        for name in ("length","connected"):
            r=plan_two_stage(s["start"],s["goal"],s["obstacles"],checkpoint_path=o/s["scene"]/"base.npz",
                             ablation_method=name,length_only=name=="length",union_hulls_only=True,
                             joint_reliabilities=JOINT_RELIABILITIES,geometry_cache=cache,require_goal_sample=True)
            print(name,r['status'],r.get('stage1_seconds'),r.get('stage2_seconds'),resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
