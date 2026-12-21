"""Thirty independent 3R queries, screened in fixed seed order before nominal solving."""
import argparse
import json
import os
import shutil
from pathlib import Path
from time import perf_counter
from unittest.mock import patch

import numpy as np

from scripts.planar3R_ablation_maps import METHODS
from scripts.planar3R_collision import is_collision_free
from scripts.planar3R_holdout import (FRACTIONS, JOINT_RELIABILITIES, LinearGCS, digest,
    generate_iris_regions, load_iris_checkpoint, make_obstacles, plan_two_stage, run_scene,
    screen, shrink, solve_with_shared_tolerance, write_json)
from scripts.planar3R_np_seeding import make_samples, generate

QUOTAS = {"circle_direct":8,"circle_offset":7,"rectangle_direct":7,"rectangle_offset":8}
LIMITS = dict(nodes=1000,edges=5000)
SLOTS = [group for i in range(8) for group,n in QUOTAS.items() if i<n]


def read(path):
    return json.loads(path.read_text())


def candidate(slot,attempt):
    group = SLOTS[slot]
    seed = 1100000+slot+1000*attempt
    rng = np.random.default_rng(10000000+seed)
    start = np.array([-2.92,-2.27,-1.24])+rng.uniform([-.17,-.26,-.32],[.22,.26,.32])
    return dict(scene=f"{group}_{seed}",seed=seed,obstacles=make_obstacles(*group.split("_"),seed),
                start=start.tolist(),goal=rng.uniform(1.27,1.76,2).tolist())


def intake(out):
    slots = [[candidate(i,j) for j in range(32)] for i in range(len(SLOTS))]
    cfg = dict(slots=slots,limits=LIMITS,quotas=QUOTAS,selection="First admissible seed per slot",
               safety=dict(audit_global=2000000,audit_local_per_parent=5000),inset=.04,regions=12)
    path = out/"intake.json"
    if path.exists() and read(path)!=cfg:
        raise ValueError("Intake changed")
    write_json(path,cfg)


def inspect(folder,s,cfg):
    start = perf_counter()
    info = dict(scene=s["scene"],accepted=False)
    def stop(reason):
        info.update(reason=reason,elapsed=perf_counter()-start)
        write_json(folder/"screen.json",info)
        return info
    if not is_collision_free(s["start"],s["obstacles"],link_radius=.02):
        return stop("start_collision")
    raw = folder/"raw.npz"
    generate_iris_regions(12,raw,resume=raw.exists(),obstacles=s["obstacles"],task=s)
    parents,meta = load_iris_checkpoint(raw,allow_empty=True)
    model = meta["model"]
    ps = [q for p in parents if (q:=shrink(p,cfg["inset"],s["start"])) is not None]
    info.update(raw=len(ps),base_seconds=perf_counter()-start)
    if not any(p.contains(s["start"]) for p in ps):
        return stop("uncovered_start")
    if len(ps)>=12:
        return stop("no_adaptive_budget")
    t = perf_counter()
    try:
        make_samples(folder,s,ps,model,design_only=True)
        info["design_seconds"] = perf_counter()-t
        t = perf_counter()
        generate(folder,s,ps,model,policies="D",budgets=(12,))
    except ValueError as exc:
        if "Insufficient" not in str(exc):
            raise
        return stop(str(exc))
    info["growth_seconds"] = perf_counter()-t
    path = folder/"D12.npz"
    regions,_ = load_iris_checkpoint(path)
    if len(regions)!=12:
        return stop("budget_shortfall")
    t = perf_counter()
    safety = screen(regions,model,dict(cfg["safety"],audit_seed=s["seed"]+3700000))
    info.update(safety=safety,screen_seconds=perf_counter()-t)
    if any(safety[k] for k in ("global_bad","local_bad","vertex_bad")):
        return stop("unsafe_cover")
    t = perf_counter()
    m = plan_two_stage(s["start"],s["goal"],s["obstacles"],checkpoint_path=path,
                       ablation_method="connected",joint_reliabilities=JOINT_RELIABILITIES,
                       geometry_only=True,require_goal_sample=True,union_hulls_only=True)
    info.update(geometry_seconds=perf_counter()-t,nodes=m.get("region_count"),
                edges=m.get("edge_count"),targets=m.get("target_set_count"))
    if m["status"]!="geometry_only":
        return stop(m["status"])
    if any(info[k]>v for k,v in cfg["limits"].items()):
        return stop("oversize")
    info.update(accepted=True,sha256=digest(path),geometry_sha256=m["geometry_sha256"],
                hull_targets_sha256=m["hull_targets_sha256"])
    return stop("accepted")


def prepare(out,slot):
    cfg = read(out/"intake.json")
    for s in cfg["slots"][slot]:
        folder = out/"intake"/s["scene"]
        folder.mkdir(exist_ok=True,parents=True)
        record = folder/"screen.json"
        info = read(record) if record.exists() else inspect(folder,s,cfg)
        print("SCREEN",slot,s["scene"],info["reason"],info.get("edges"),flush=True)
        if info["accepted"]:
            return
    raise ValueError("All candidates exhausted")


def freeze(out):
    cfg = read(out/"intake.json")
    selected = []
    for slot in cfg["slots"]:
        for s in slot:
            src = out/"intake"/s["scene"]
            info = read(src/"screen.json")
            if not info["accepted"]:
                continue
            dst = out/s["scene"]
            dst.mkdir(exist_ok=True)
            if digest(src/"D12.npz")!=info["sha256"]:
                raise ValueError("Changed input")
            shutil.copyfile(src/"D12.npz",dst/"base.npz")
            write_json(dst/"audit.json",dict(scene=s["scene"],passed=True,files={"base":info},
                                             bridge={"status":"disabled"}))
            selected.append(s)
            break
    assert len(selected)==len({tuple(s["start"]) for s in selected})==len({tuple(s["goal"]) for s in selected})==30
    protocol = dict(scenes=selected,methods=list(METHODS),common_graph=True,cover="D12",
                    optimize_slice=True,paths=100,trials=150,relative_gap=.0001,threads=2,
                    locks=FRACTIONS,failures=[1/3]*3,fallback_seconds=.5,intake=digest(out/"intake.json"),
                    nominal_preprocessing=False,retain_rounded_results=False,bridge="disabled",
                    prepare_geometry=True)
    if (out/"protocol.json").exists() and read(out/"protocol.json")!=protocol:
        raise ValueError("Existing cohort changed")
    write_json(out/"protocol.json",protocol)
    sweep = out/"sweep"
    sweep.mkdir(exist_ok=True)
    eps = {"eps_010":.1,"eps_050":.5,"eps_100":1.0}
    for s in selected:
        dst = sweep/s["scene"]
        dst.mkdir(exist_ok=True)
        for f in ("base.npz","audit.json"):
            shutil.copyfile(out/s["scene"]/f,dst/f)
    write_json(sweep/"protocol.json",dict(protocol,methods=list(eps),epsilon_sweep=eps))


def fast_nominal(self,rounding,preprocessing,verbose):
    # Nominal graphs are 3D. Leave 2D recovery settings unchanged.
    if self.regions[0].ambient_dimension()==3:
        self.retain_rounded_results = False
        preprocessing = False
    return solve_with_shared_tolerance(self,rounding,preprocessing,verbose)


def solve(out,index):
    cfg = read(out/"protocol.json")
    s = cfg["scenes"][index]
    if os.environ.get("PLANAR3R_MOSEK_THREADS")!="2":
        raise ValueError("Expected two MOSEK threads")
    keys = cfg["methods"]
    offset = index%len(keys)
    cfg["methods"] = keys[offset:]+keys[:offset]
    with patch.object(LinearGCS,"solveGCS",fast_nominal):
        run_scene(out,s,cfg)
    folder = out/s["scene"]
    audit = read(folder/"audit.json")["files"]["base"]
    for m in read(folder/"result.json")["methods"].values():
        for key in ("geometry_sha256","hull_targets_sha256"):
            if m[key]!=audit[key]:
                raise ValueError("Geometry changed after enrollment")


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out",type=Path)
    p.add_argument("phase",choices=("intake","prepare","freeze","solve","offline","sweep"))
    p.add_argument("slot",type=int,nargs="?")
    args = p.parse_args()
    args.out.mkdir(exist_ok=True,parents=True)
    if args.phase in ("intake","freeze"):
        globals()[args.phase](args.out)
    elif args.phase=="sweep":
        solve(args.out/"sweep",args.slot)
    elif args.phase=="offline":
        from scripts.planar3R_ablation_audit import audit
        s = read(args.out/"protocol.json")["scenes"][args.slot]
        audit(args.out/s["scene"],s)
    else:
        globals()[args.phase](args.out,args.slot)
