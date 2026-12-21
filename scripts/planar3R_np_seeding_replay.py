"""Replay all four audited IRIS-NP covers on the same frozen 3R failures."""
import argparse
import importlib.metadata
import json
import os
from pathlib import Path
from unittest.mock import patch

import numpy as np
from pydrake.solvers import MosekSolver

from scripts.planar3R_ablation_maps import METHODS
from scripts.planar3R_equal_failure_benchmark import GRID_SIZES
from scripts.planar3R_recovery_bridge_replay import (
    DEFAULT_FALLBACK_SECONDS, GAP, LinearGCS, check, describe, digest, frozen_trials,
    load_iris_checkpoint, solve, solve_with_shared_tolerance, validate, write_json)

ROOT = Path("results/planar3r")
NOMINAL = ROOT/"ablation_3r_01"
SEEDS = ROOT/"np_seeding_01"
COVERS = ("A","D12","D16","D24")


def read(path):
    return json.loads(path.read_text())


def order(i):
    # Balanced four-treatment Williams design.
    return tuple(COVERS[(i+k)%4] for k in (0,1,3,2))


def inputs(scene):
    source = NOMINAL/scene
    data = read(source/"result.json")
    if (not data["complete"] or data["scene"]!=scene or set(data["methods"])!=set(METHODS)
            or data["audit_sha256"]!=digest(source/"audit.json")
            or data["protocol_sha256"]!=digest(NOMINAL/"protocol.json")):
        raise ValueError("Invalid source")
    paths = {}
    previous = []
    hashes = {"nominal":digest(source/"result.json")}
    for key,label in zip(COVERS,("A0","filtered12","filtered16","filtered24")):
        path = source/"base.npz" if key=="A" else SEEDS/scene/f"{label}.npz"
        audit = read(SEEDS/scene/f"{label}_audit.json")
        ps,meta = load_iris_checkpoint(path)
        if key=="A":
            model = meta["model"]
        if (not audit["passed"] or audit["sha256"]!=digest(path) or audit["scene"]!=scene
                or audit["regions"]!=len(ps) or meta["model"]!=model
                or model["obstacles"]!=data["obstacles"] or len(ps)<len(previous)
                or any(not np.array_equal(a.A,b.A) or not np.array_equal(a.b,b.b)
                       for a,b in zip(previous,ps))):
            raise ValueError(f"Invalid cover {path}")
        paths[key] = path
        hashes[key] = digest(path)
        previous = ps
    for m in data["methods"].values():
        if check(m["waypoints"],model)!="passed":
            raise ValueError("Invalid nominal")
        list(frozen_trials(m))
    return data,paths,model,hashes


def prepare(out, optimize_slice=False):
    scenes = [s["scene"] for s in read(NOMINAL/"protocol.json")["scenes"]]
    if len(set(scenes))!=6:
        raise ValueError("Expected six scenes")
    cfg = dict(optimize_slice=optimize_slice,scenes=scenes,methods=list(METHODS),covers=list(COVERS),
               inputs={s:inputs(s)[3] for s in scenes},threads=2,relative_gap=GAP,
               fallback_seconds=DEFAULT_FALLBACK_SECONDS,grid_sizes=list(GRID_SIZES),
               order=[order(i) for i in range(4)],script_sha256=digest(Path(__file__)),
               versions={k:importlib.metadata.version(k) for k in ("drake","mosek","numpy","scipy")})
    out.mkdir(parents=True,exist_ok=True)
    if (out/"protocol.json").exists():
        raise FileExistsError("Use run to resume an existing protocol")
    write_json(out/"protocol.json",cfg)


def run(out,index):
    cfg = read(out/"protocol.json")
    scene = cfg["scenes"][index]
    d,paths,model,hashes = inputs(scene)
    if cfg["inputs"][scene]!=hashes or cfg["script_sha256"]!=digest(Path(__file__)):
        raise ValueError("Inputs changed")
    if os.environ.get("PLANAR3R_MOSEK_THREADS")!="2":
        raise ValueError("Expected two MOSEK threads")
    license_handle = MosekSolver().AcquireLicense()
    if license_handle is None:
        raise RuntimeError("MOSEK license unavailable")
    with patch.object(LinearGCS,"solveGCS",solve_with_shared_tolerance):
        for mi,name in enumerate(METHODS):
            dst = out/f"{scene}_{name}.json"
            if dst.exists():
                if read(dst)["inputs"]!=hashes:
                    raise ValueError("Stale result")
                continue
            trials = {key:[] for key in COVERS}
            for i,t in enumerate(frozen_trials(d["methods"][name])):
                for key in order(index+mi+i):
                    r = solve(t,paths[key],d["goal"],cfg["optimize_slice"])
                    validate(r,model)
                    trials[key].append(r)
            write_json(dst,dict(scene=scene,method=name,inputs=hashes,recovery=trials))
            print("COMPLETE",scene,name,[describe(v)["total"] for v in trials.values()],flush=True)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out",type=Path)
    parser.add_argument("phase",choices=("prepare","run"))
    parser.add_argument("index",type=int,nargs="?")
    parser.add_argument("--optimize-slice",action="store_true")
    args = parser.parse_args()
    if args.phase=="prepare":
        prepare(args.out,args.optimize_slice)
    else:
        run(args.out,args.index)
