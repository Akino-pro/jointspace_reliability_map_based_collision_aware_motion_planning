"""Six fixed unseen scenes. Compare three planning pipelines and paired recovery covers."""
import argparse
import hashlib
import json
import os
from itertools import product
from pathlib import Path
from unittest.mock import patch

import numpy as np
from pydrake.common import RandomGenerator
from pydrake.geometry.optimization import VPolytope

from gcs.linear import LinearGCS
from scripts.planar3R_drake_iris import generate_iris_regions
from scripts.planar3R_equal_failure_benchmark import JOINT_RELIABILITIES, recover
from scripts.planar3R_iris_regions import load_iris_checkpoint, save_iris_checkpoint
from scripts.planar3R_lock_design import design_locks
from scripts.planar3R_obstacle_benchmark import make_obstacles, write_json
from scripts.planar3R_obstacle_rerun import FRACTIONS, solve_with_shared_tolerance
from scripts.planar3R_recovery_bridge_replay import solve, validate
from scripts.planar3R_recovery_coverage_audit import free_centers
from scripts.planar3R_saved_path_audit import check
from scripts.planar3R_two_stage_gcs_planner import plan_two_stage
from scripts.planar3R_vcc_batch import FROZEN, covered
from scripts.planar3R_vcc_bridge import bridge
from scripts.planar3R_vcc_guided import targets
from scripts.planar3R_vcc_inset import inset_region

METHODS = ["connected", "kinematic", "length"]
SEEDS = [970001,970002,970003,970004,970005,970006]


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def freeze(out,preserve_start=False):
    old = [json.loads(p.read_text()) for p in sorted(FROZEN.glob("*_??.json"))]
    assert len(old)==30 and not set(SEEDS).intersection(d["seed"] for d in old)
    assert all(d["start"]==old[0]["start"] and d["goal"]==old[0]["goal"] for d in old)
    specs = []
    for i,(shape,layout) in enumerate(product(("circle","rectangle"),("direct","offset","passage"))):
        seed = SEEDS[i]
        obs = make_obstacles(shape,layout,seed)
        assert all(d["obstacles"]!=obs for d in old)
        specs.append(dict(scene=f"{shape}_{layout}_{seed}",seed=seed,obstacles=obs,
                          start=old[0]["start"],goal=old[0]["goal"]))
    config = dict(scenes=specs,methods=METHODS,raw_max=18,inset=.04,audit_seed=950013,
                  audit_global=500000,audit_local_per_parent=1000,inspect_vertices=True,
                  paths=100,trials=150,relative_gap=.0001,threads=2,fallback_seconds=.5,
                  failures=[1/3]*3,locks=FRACTIONS,bridge="recovery only, at most one certified box",
                  controls="connected and length share cells. Kinematic uses its own partition.",
                  primary="all three nominal successes, original cover. Count all failures separately.")
    if preserve_start:
        config["preserve_start"] = "Cap inset at half each face slack in raw parents containing start"
    path = out/"protocol.json"
    if path.exists() and json.loads(path.read_text())!=config:
        raise ValueError("Protocol changed")
    write_json(path,config)
    return config


def screen(regions,model,cfg):
    def safe(q):
        return free_centers(q,np.array(model["link_lengths"]),model["obstacles"],model["link_radius"])
    rng = np.random.default_rng(cfg["audit_seed"])
    count = bad = total = 0
    for _ in range(cfg["audit_global"]//10000):
        q = rng.uniform(-np.pi,np.pi,(10000,3))
        ok,inside = safe(q),covered(regions,q)
        bad += int((~ok & inside).sum())
        count += int((ok & inside).sum())
        total += int(ok.sum())
    generator = RandomGenerator(cfg["audit_seed"]+1)
    vertices,local = [],[]
    for region in regions:
        poly = region.to_drake()
        vertices.extend(VPolytope(poly).vertices().T)
        x = poly.ChebyshevCenter()
        for _ in range(cfg["audit_local_per_parent"]):
            x = poly.UniformSample(generator,x,mixing_steps=20)
            local.append(x)
    return dict(coverage=count/total,global_bad=bad,local_bad=int((~safe(np.array(local))).sum()),
                vertices=len(vertices),vertex_bad=int((~safe(np.array(vertices))).sum()))


def shrink(p,margin,start):
    q = inset_region(p,margin)
    if q is not None and start is not None and np.all(p.A@start <= p.b):
        return type(p)(p.A.copy(),np.maximum(q.b,(p.b+p.A@start)*.5))
    return q


def prepare(out,s,cfg):
    folder = out/s["scene"]
    folder.mkdir(exist_ok=True)
    raw = folder/"raw.npz"
    generate_iris_regions(cfg["raw_max"],raw,resume=raw.exists(),obstacles=s["obstacles"])
    parents,meta = load_iris_checkpoint(raw)
    model = meta["model"]
    if model["obstacles"]!=s["obstacles"]:
        raise ValueError("Unexpected scene geometry")
    start = s["start"] if cfg.get("preserve_start") else None
    regions = [q for p in parents if (q:=shrink(p,cfg["inset"],start)) is not None]
    if not regions:
        raise ValueError("No interior regions retained")
    result = dict(scene=s["scene"],raw=len(parents),parents=len(regions),
                  start=any(p.contains(s["start"]) for p in regions))
    goals,_ = targets(s,model)
    result["covered_safe_goals"] = int(covered(regions,goals).sum())
    records = design_locks(np.array(s["start"]),s["goal"],goals,model)
    extra,report = bridge(regions,model,records)
    result["bridge"] = report
    result["files"] = {}
    for name,sets in [("base",regions),("bridge",regions+[extra] if extra is not None else regions)]:
        path = folder/f"{name}.npz"
        save_iris_checkpoint(path,sets,dict(model=model,scene=s["scene"],inset=cfg["inset"],cover=name))
        audit = screen(sets,model,cfg) if name=="base" or extra is not None else result["files"]["base"].copy()
        result["files"][name] = dict(audit,sha256=digest(path))
    result["passed"] = bool(result["start"] and result["covered_safe_goals"] and
                            not any(a[k] for a in result["files"].values()
                                    for k in ("global_bad","local_bad","vertex_bad")))
    write_json(folder/"audit.json",result)
    print("SCREEN",result,flush=True)


def run_scene(out,s,cfg):
    folder = out/s["scene"]
    audit = json.loads((folder/"audit.json").read_text())
    if not audit["passed"]:
        print("REJECTED",s["scene"],flush=True)
        return
    for key,record in audit["files"].items():
        if digest(folder/f"{key}.npz")!=record["sha256"]:
            raise ValueError("Changed checkpoint")
    checkpoint = folder/"base.npz"
    _,meta = load_iris_checkpoint(checkpoint)
    model = meta["model"]
    if model["obstacles"]!=s["obstacles"]:
        raise ValueError("Checkpoint and scene mismatch")
    report = folder/"result.json"
    data = json.loads(report.read_text()) if report.exists() else dict(s,methods={},complete=False,
            protocol_sha256=digest(out/"protocol.json"),audit_sha256=digest(folder/"audit.json"))
    if data["protocol_sha256"]!=digest(out/"protocol.json") or data["audit_sha256"]!=digest(folder/"audit.json"):
        raise ValueError("Protocol or checkpoint changed")
    if data["complete"]:
        return

    def save():
        write_json(report,data)

    geometry = {}
    ablation = cfg.get("common_graph",False)
    if cfg.get("prepare_geometry"):
        setup = plan_two_stage(s["start"],s["goal"],s["obstacles"],checkpoint_path=checkpoint,
                               joint_reliabilities=JOINT_RELIABILITIES,geometry_cache=geometry,
                               geometry_only=True,union_hulls_only=True,ablation_method="connected",
                               require_goal_sample=True)
        if setup["status"]!="geometry_only":
            raise ValueError("Failed to reproduce screened geometry")
        data["shared_setup_seconds"] = setup["total_seconds"]
    for name in cfg["methods"]:
        if name not in data["methods"]:
            m = plan_two_stage(s["start"],s["goal"],s["obstacles"],checkpoint_path=checkpoint,
                               union_hulls_only=True,length_only=name=="length",
                               joint_reliabilities=JOINT_RELIABILITIES,geometry_cache=geometry,
                               connectivity_map=not ablation and name!="kinematic",require_goal_sample=True,
                               ablation_method=("connected" if name in cfg.get("epsilon_sweep",{})
                                                else name if ablation else None),
                               reliability_epsilon=cfg.get("epsilon_sweep",{}).get(name,.01),
                               max_rounded_paths=cfg["paths"],max_rounding_trials=cfg["trials"],
                               stage2_max_rounded_paths=cfg["paths"],stage2_max_rounding_trials=cfg["trials"])
            m.update(mosek_threads=2,recovery=[],bridge_recovery=[])
            data["methods"][name] = m
            save()
        m = data["methods"][name]
        print("NOMINAL",s["scene"],name,m["status"],m.get("edge_count"),flush=True)
    geometry.clear()
    keys = ["region_count","edge_count","hull_targets_sha256"]
    compared = cfg["methods"] if ablation else ["connected","length"]
    if ablation:
        keys.append("geometry_sha256")
    for key in keys:
        values = {data["methods"][name].get(key) for name in compared}
        if len(values)!=1 or (ablation and None in values):
            raise ValueError(f"Shared geometry mismatch: {key}")
    for name,m in data["methods"].items():
        if not m["success"]:
            continue
        if check(m["waypoints"],model)!="passed":
            raise ValueError("Nominal path segment check failed")
        m["path_length"] = float(np.linalg.norm(np.diff(m["waypoints"],axis=0),axis=1).sum())
        recover(m,checkpoint,s["goal"],cfg["fallback_seconds"],save,
                optimize_slice=cfg.get("optimize_slice",False))
        trials = m["recovery"]
        if len(trials)!=30:
            raise ValueError("Missing lock conditions")
        for t in trials:
            validate(t,model)
        if audit["bridge"]["status"]=="bridged":
            extra = m["bridge_recovery"]
            for t in trials[len(extra):]:
                r = solve(t,folder/"bridge.npz",s["goal"])
                validate(r,model)
                extra.append(r)
                save()
        print("RECOVERY",s["scene"],name,sum(t["slice_success"] for t in trials),
              sum(t["success"] for t in trials),flush=True)
    data["complete"]=True
    save()
    print("COMPLETE",s["scene"],flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out",type=Path)
    parser.add_argument("phase",choices=("prepare","run"))
    parser.add_argument("--preserve-start",action="store_true")
    args = parser.parse_args()
    args.out.mkdir(exist_ok=True,parents=True)
    cfg = freeze(args.out,args.preserve_start)
    if os.environ.get("PLANAR3R_MOSEK_THREADS")!="2":
        parser.error("Set PLANAR3R_MOSEK_THREADS=2")
    with patch.object(LinearGCS,"solveGCS",solve_with_shared_tolerance):
        for s in cfg["scenes"]:
            print(args.phase,s["scene"],flush=True)
            if args.phase=="prepare":
                if not (args.out/s["scene"]/"audit.json").exists():
                    prepare(args.out,s,cfg)
            else:
                run_scene(args.out,s,cfg)


if __name__=="__main__":
    main()
