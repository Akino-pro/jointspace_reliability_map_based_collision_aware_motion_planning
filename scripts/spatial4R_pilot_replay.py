"""Independent covered locks or online path locks for the spatial pilot."""
import json
from pathlib import Path
import sys
from time import perf_counter
from unittest.mock import patch

import numpy as np
from scripts.spatial4R_pilot import (arm, masks, inputs, IK_STARTS, FRACTIONS, LinearGCS,
    plan_after_failure, tuned, write_json, digest, METHODS, task_branches)


def certify(path,obs):
    # Bound displacement of every capsule point by the downstream DH reach.
    lever = np.cumsum(np.hypot(arm.A,arm.D)[::-1])[::-1]
    def segment(a,b,depth):
        mid = (a+b)/2
        margin = float(lever@np.abs(a-b)/2)
        if arm.collision_free(mid,obs,arm.LINK_RADIUS+margin):
            return True
        if not depth or not arm.collision_free(mid,obs):
            return False
        return segment(a,mid,depth-1) and segment(mid,b,depth-1)
    return all(arm.collision_free(q,obs) for q in path) and all(
        segment(a,b,18) for a,b in zip(path,path[1:]))


def samples(ps,obs,index):
    rng = np.random.default_rng(90870+index)
    for i in range(12):
        p = ps[i%len(ps)].to_drake()
        from pydrake.common import RandomGenerator
        q = p.UniformSample(RandomGenerator(int(rng.integers(2**30))),p.ChebyshevCenter(),mixing_steps=80)
        if not arm.collision_free(q,obs):
            raise ValueError("Unsafe independent sample")
        yield "audit",i,q


def paths(data,obs):
    for name in METHODS:
        m = data["methods"][name]
        if not m["success"]:
            continue
        x = np.array(m["waypoints"])
        if not certify(x,obs):
            raise ValueError("Uncertified nominal path")
        arc,ids = np.unique(np.r_[0.,np.cumsum(np.linalg.norm(np.diff(x,axis=0),axis=1))],return_index=True)
        for f in FRACTIONS:
            yield name,f,np.array([np.interp(f*arc[-1],arc,col) for col in x[ids].T])


def recover(q,j,goal,path,obs,direct=False):
    began = perf_counter()
    with patch.object(LinearGCS,"solveGCS",tuned):
        t = plan_after_failure(q,j+1,goal,checkpoint_path=path,ik_max_starts=IK_STARTS,
                               max_paths=100,max_trials=150)
    t.update(slice_success=t["success"],slice_status=t["status"],slice_s=t["total_seconds"])
    if direct and t["status"]=="no_path_in_iris_coverage":
        started = perf_counter()
        for g in sorted(np.array(t["collision_free_ik_solutions"]),key=lambda x:np.linalg.norm(x-q)):
            if abs(g[j]-q[j])>1e-8 or np.linalg.norm(arm.position(g)-goal)>1e-6:
                raise ValueError("Invalid locked goal")
            if certify([q,g],obs):
                length = float(np.linalg.norm(g-q))
                t.update(success=True,status="direct_success",message="Certified straight segment",
                         waypoints=[q.tolist(),g.tolist()],path_length=length,cost=length,
                         locked_joint_error=float(abs(g[j]-q[j])),collision_free=True,
                         endpoint_error=float(np.linalg.norm(arm.position(g)-goal)))
                break
        t["direct_s"] = perf_counter()-started
    t["total_seconds"] = perf_counter()-began
    return t


def replay(folder,mode,legacy_direct=False):
    cfg,path,ps,obs,start,goal = inputs(folder)
    output = folder/(mode+".json")
    branches,_ = task_branches(cfg,ps,goal)
    kin,safe,reach = masks(ps,branches,obs)
    if mode=="online":
        nominal = json.loads((folder/"nominal.json").read_text())
        if nominal["cover_sha256"]!=cfg["sha256"] or len(nominal["methods"])!=4:
            raise ValueError("Incomplete or mismatched nominal results")
        iterator = paths(nominal,obs)
    elif mode=="fixed":
        from scripts.spatial4R_expand import BASE
        previous = BASE/str(cfg["index"])
        old = json.loads((previous/"nominal.json").read_text())
        if old["cover_sha256"]!=cfg["source_sha256"]:
            raise ValueError("Changed source")
        iterator = paths(old,obs)
    elif mode=="audit":
        iterator = samples(ps,obs,cfg["index"])
    else:
        raise ValueError(mode)
    src = digest(folder/("nominal.json" if mode=="online" else "cover.json"))
    if mode=="fixed":
        src += digest(previous/"nominal.json")
    allow_direct = mode!="audit" and legacy_direct
    data = json.loads(output.read_text()) if output.exists() else dict(source=src,rows=[],direct_fallback=allow_direct)
    if data.get("direct_fallback",mode!="audit" and cfg.get("direct_fallback",False))!=allow_direct:
        raise ValueError("Different recovery protocol. Use a new output directory.")
    if data["source"]!=src:
        raise ValueError("Changed inputs")
    rows = data["rows"]
    done = {(r["method"],r["position"],r["joint"]) for r in rows}
    for name,f,q in iterator:
        for j in range(4):
            if (name,f,j+1) in done:
                continue
            def hit(intervals):
                return any(a-1e-8<=q[j]<=b+1e-8 for a,b in intervals)
            pred = any(p.contains(q) and hit(reach[j][i]) for i,p in enumerate(ps))
            t = recover(q,j,goal,path,obs,direct=allow_direct)
            if t["success"]:
                x = np.array(t["waypoints"])
                if (np.max(np.abs(x[:,j]-q[j]))>1e-8 or np.linalg.norm(x[0]-q)>1e-6
                    or np.linalg.norm(arm.position(x[-1])-goal)>1e-6 or not certify(x,obs)):
                    raise ValueError("Invalid recovery")
            rows.append(dict(method=name,position=f,joint=j+1,kinematic=hit(kin[j]),
                             collision=hit(safe[j]),connected=pred,trial=t))
        print(mode,name,f,len(rows),sum(r["trial"]["success"] for r in rows),flush=True)
        write_json(output,data)


if __name__=="__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("folder",type=Path)
    parser.add_argument("mode",choices=("audit","fixed","online"))
    parser.add_argument("--legacy-direct",action="store_true",help="Reproduce the historical direct fallback")
    args = parser.parse_args()
    replay(args.folder,args.mode,args.legacy_direct)
