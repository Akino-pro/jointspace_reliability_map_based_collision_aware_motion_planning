"""Independent locked-state comparison. Grid misses are not proofs of infeasibility."""
import argparse
import json
from pathlib import Path
import time

import numpy as np

from scripts.planar3R_ablation_maps import projections
from scripts.planar3R_holdout import (JOINT_RELIABILITIES, covered, digest, load_iris_checkpoint,
                                     targets, write_json)
from scripts.planar3R_gcs_planner import reliability_region_sets_from_source
from scripts.planar3R_lock_design import LockDesign, locked_joint_ik
from scripts.planar3R_collision import is_collision_free
from scripts.planar3R_recovery_coverage_audit import grid_path, free_centers
from scripts.planar3R_ssm_interval_audit import overlaps, recovery_intervals

SEED = 842501
SIZES = (301, 501)


def sample(scene, model, parents, count=32, seed=SEED):
    rng = np.random.default_rng(seed+scene["seed"])
    goals,_ = targets(scene,model)
    start = np.array(scene["start"])
    for kind in ("uniform","interpolation"):
        qs = (rng.uniform(-np.pi,np.pi,(4096,3)) if kind=="uniform" else
              start+rng.random((4096,1))*(goals[rng.integers(len(goals),size=4096)]-start))
        ok = covered(parents,qs) & free_centers(qs,np.array(model["link_lengths"]),
                                               model["obstacles"],model["link_radius"])
        if ok.sum()<count:
            raise ValueError("Insufficient covered configurations")
        for q in qs[ok][:count]:
            for j in range(3):
                yield kind,q,j


def score(rows, name, reference="grid"):
    a = np.array([r[name] for r in rows],dtype=bool)
    b = np.array([r[reference] for r in rows],dtype=bool)
    tp,tn,fp,fn = [int(x.sum()) for x in (a&b,~a&~b,a&~b,~a&b)]
    def ratio(x,y):
        return x/y if y else None
    return dict(n=len(rows),tp=tp,tn=tn,fp=fp,fn=fn,accuracy=ratio(tp+tn,len(rows)),
                precision=ratio(tp,tp+fp), recall=ratio(tp,tp+fn), f1=ratio(2*tp,2*tp+fp+fn),
                fpr=ratio(fp,fp+tn),fnr=ratio(fn,fn+tp))


def audit(folder,scene):
    if digest(folder/"base.npz")!=json.loads((folder/"audit.json").read_text())["files"]["base"]["sha256"]:
        raise ValueError("Cover changed")
    ps,meta = load_iris_checkpoint(folder/"base.npz")
    model = meta["model"]
    lengths = np.array(model["link_lengths"])
    obs,radius = model["obstacles"],model["link_radius"]
    t = time.monotonic()
    ssms = reliability_region_sets_from_source("goal",None,scene["goal"],0,JOINT_RELIABILITIES)[0]["ssms"]
    kin,safe = projections(ssms,model)
    reach = recovery_intervals(ssms,ps,model,list(overlaps(ps)),clip=True)
    elapsed = time.monotonic()-t
    rows = []
    for kind,q,j in sample(scene,model,ps):
        solutions,degenerate = locked_joint_ik(scene["goal"],j+1,q[j],lengths)
        if degenerate:
            raise ValueError("Degenerate IK")
        goals = [x for x in solutions if is_collision_free(x,obs,lengths,radius)]
        def hit(spans):
            return bool(any(lo-1e-8<=q[j]<=hi+1e-8 for lo,hi in spans))
        pred = any(p.contains(q) and hit(reach[j][i]) for i,p in enumerate(ps))
        size = None
        if goals:
            for n in SIZES:
                path = grid_path(q,goals,[k for k in range(3) if k!=j],lengths,obs,radius,n)
                if path is not None:
                    if np.max(np.abs(path[:,j]-q[j]))>1e-8:
                        raise ValueError("Lock changed")
                    size = n
                    break
        rows.append(dict(scene=scene["scene"],kind=kind,q=q.tolist(),joint=j+1,
                         goals=[x.tolist() for x in goals],ik=bool(len(solutions)),safe_ik=bool(goals),
                         kinematic=hit(kin[j]),collision=hit(safe[j]),connected=pred,
                         grid=size is not None,size=size))
    design = LockDesign(ps,rows)
    goal,actual = design.masks(range(len(ps)))
    for r,g,a in zip(rows,goal,actual):
        r.update(goal_covered=bool(g),slice_connected=bool(a))
    write_json(folder/"independent.json",dict(seed=SEED+scene["seed"],sizes=SIZES,
                                               map_seconds=elapsed,rows=rows))
    return rows


def main(out):
    cfg = json.loads((out/"protocol.json").read_text())
    rows = []
    for scene in cfg["scenes"]:
        folder = out/scene["scene"]
        rows.extend(audit(folder,scene))
        print(scene["scene"],len(rows),flush=True)
    summary = {}
    for j in range(4):
        subset = [r for r in rows if not j or r["joint"]==j]
        summary[str(j)] = {name:score(subset,name) for name in ("kinematic","collision","connected")}
    for k,ref in (("kinematic","ik"),("collision","safe_ik"),("connected","slice_connected")):
        summary[k+"_check"] = score(rows,k,ref)
    misses = [r for r in rows if r["grid"] and not r["connected"]]
    summary["misses"] = dict(total=len(misses),uncovered=sum(not r["goal_covered"] for r in misses),
                              disconnected=sum(r["goal_covered"] and not r["slice_connected"] for r in misses),
                              interval=sum(r["slice_connected"] for r in misses))
    write_json(out/"independent_summary.json",summary)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out",type=Path)
    main(parser.parse_args().out)
