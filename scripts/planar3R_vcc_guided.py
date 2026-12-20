"""Add matched goal and corridor seeds to existing VCC covers, then limit graph growth."""
import argparse
import hashlib
import json
import resource
import sys
import time
from itertools import combinations
from pathlib import Path

import networkx as nx
import numpy as np
from pydrake.common import Parallelism
from pydrake.geometry.optimization import HPolyhedron, Hyperellipsoid
from pydrake.planning import IrisNp2, IrisNp2Options, IrisZo, IrisZoOptions

from scripts.planar3R_gcs_planner import reliability_region_sets_from_source
from scripts.planar3R_iris_regions import (ReliablePolytope, load_iris_checkpoint,
                                          save_iris_checkpoint, polytope_adjacency)
from scripts.planar3R_obstacle_benchmark import write_json
from scripts.planar3R_recovery_coverage_audit import free_centers
from scripts.planar3R_two_point_ssm_views import refine_ik_configuration
from scripts.planar3R_vcc_batch import FROZEN, NP, PILOTS, covered, run_worker
from scripts.planar3R_vcc_inset import inset_region
from scripts.planar3R_vcc_probe import make_checker


def targets(scene, model):
    start = np.array(scene["start"])
    branches = reliability_region_sets_from_source("goal", None, scene["goal"], 0, (2/3,)*3)[0]["ssms"]
    points = np.array([q for branch in branches for x in branch
                       if (q := refine_ik_configuration(x, *scene["goal"])) is not None])
    lengths = np.array(model["link_lengths"])
    obs, radius = model["obstacles"], model["link_radius"]
    safe = points[free_centers(points, lengths, obs, radius)]
    pool = safe[free_centers(safe, lengths, obs, radius+.06)]
    # Workspace clearance alone does not imply clearance in joint space.
    directions = np.random.default_rng(40201).normal(size=(128,3))
    directions /= np.linalg.norm(directions,axis=1)[:,None]
    shell = pool[:,None,:] + .13*directions
    pool = pool[free_centers(shell, lengths, obs, radius).all(axis=1)]
    if len(pool) < 3:
        raise ValueError("Insufficient goal samples with clearance")
    visible = free_centers(np.linspace(start, pool, 101), lengths, obs, radius+.025).all(axis=0)
    subset = pool[visible] if visible.any() else pool
    first = subset[np.argmin(np.linalg.norm(subset-start, axis=1))]
    seeds = [first]
    for candidates in (pool, subset):
        distances = np.linalg.norm(candidates[:,None,:]-np.array(seeds),axis=2).min(axis=1)
        if distances.max() > 1e-4:
            seeds.append(candidates[distances.argmax()])
    if visible.any():
        seeds.append(.45*start + .55*first)
    return safe, np.array(seeds)


def inflate(scene, backend, source, output):
    began = time.perf_counter()
    d = json.loads((FROZEN/f"{scene}.json").read_text())
    path = source/backend/f"{scene}.npz"
    _, meta = load_iris_checkpoint(path)
    cfg, model = meta["settings"], meta["model"]
    if (model != load_iris_checkpoint(NP/path.name)[1]["model"] or model["obstacles"] != d["obstacles"]
            or meta["backend"] != backend or "inset_radians" in meta):
        raise ValueError("Expected matching raw VCC input")
    _, seeds = targets(d, model)
    checker = make_checker(model)
    domain = HPolyhedron.MakeBox(np.full(3,-np.pi),np.full(3,np.pi))
    fn, options = {"np2":(IrisNp2,IrisNp2Options), "zo":(IrisZo,IrisZoOptions)}[backend]
    regions = []
    for i, q in enumerate(seeds):
        if not checker.CheckConfigCollisionFree(q):
            raise ValueError("Drake rejected a seed")
        opts = options()
        common = opts.sampled_iris_options
        common.parallelism = Parallelism(1)
        common.random_seed = cfg["seed"]+100+i
        common.configuration_space_margin = cfg["margin"]
        common.epsilon = cfg["epsilon"]
        common.max_iterations = cfg["iterations"]
        print("seed", i, q, flush=True)
        poly = fn(checker, Hyperellipsoid.MakeHypersphere(.005,q), domain, opts)
        regions.append(ReliablePolytope(poly.A().copy(),poly.b().copy()))
    report = dict(backend=backend, scene=scene, model=model, seeds=seeds.tolist(), settings=cfg,
                  source_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                  extra_s=time.perf_counter()-began, peak_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    save_iris_checkpoint(output,regions,report)


def select(regions, start, goals, samples, budget, guided_indices, accept=None, design=None, require_connected=False):
    """Compare subsets on independent design samples, never the frozen lock outcomes."""
    graph = nx.Graph()
    graph.add_nodes_from(range(len(regions)))
    graph.add_edges_from(polytope_adjacency(regions))
    starts = {i for i,p in enumerate(regions) if p.contains(start)}
    if not starts:
        raise ValueError("Start uncovered")
    goal_masks = np.array([covered([p],goals) for p in regions])
    free_masks = np.array([covered([p],samples) for p in regions])
    ranked = []
    for ids in combinations(range(len(regions)),min(budget,len(regions))):
        if not starts.intersection(ids) or not guided_indices.intersection(ids):
            continue
        g = graph.subgraph(ids)
        reachable = set().union(*(nx.node_connected_component(g,i) for i in starts.intersection(ids)))
        if require_connected and len(reachable) != len(ids):
            continue
        goal_fraction = float(goal_masks[sorted(reachable)].any(axis=0).mean())
        volume = float(free_masks[list(ids)].any(axis=0).mean())
        objective = goal_fraction + volume
        if design is not None:
            locked_goal, connected = design.fractions(ids)
            objective += locked_goal + 2*connected
        score = (objective, goal_fraction, -g.number_of_edges())
        if goal_fraction > 0:
            ranked.append((score,ids))
    for _, ids in sorted(ranked,key=lambda item:item[0],reverse=True):
        if accept is None or accept(ids):
            return list(ids)
    raise ValueError("No qualifying subset with reachable safe goal samples")


def combine(scene, backend, source, output, budget, margin, edge_limit=0, lock_aware=False, require_connected=False):
    began = time.perf_counter()
    d = json.loads((FROZEN/f"{scene}.json").read_text())
    path = source/backend/f"{scene}.npz"
    original, meta = load_iris_checkpoint(path)
    extra, info = load_iris_checkpoint(output/"seeds"/backend/path.name)
    if info["source_sha256"] != hashlib.sha256(path.read_bytes()).hexdigest():
        raise ValueError("Inconsistent guided seed cache")
    model = meta["model"]
    goals, seeds = targets(d,model)
    if seeds.tolist() != info["seeds"]:
        raise ValueError("Seed set changed")
    samples = np.random.default_rng(192734).uniform(-np.pi,np.pi,(8192,3))
    samples = samples[free_centers(samples,np.array(model["link_lengths"]),model["obstacles"],model["link_radius"])]
    candidates, names, guided = [], [], set()
    for i,p in enumerate(original+extra):
        q = inset_region(p,margin)
        if q is None:
            continue
        if i >= len(original):
            guided.add(len(candidates))
        names.append(f"vcc_{i}" if i<len(original) else f"seed_{i-len(original)}")
        candidates.append(q)
    design = None
    if lock_aware:
        from scripts.planar3R_lock_design import LockDesign, design_locks
        records = design_locks(np.array(d["start"]), d["goal"], goals, model)
        design = LockDesign(candidates, records)
        design_file = output/f"{scene}_design.json"
        if design_file.exists() and json.loads(design_file.read_text()) != records:
            raise ValueError("Lock samples differ between backends")
        write_json(design_file, records)
    checks = []
    if edge_limit:
        from scripts.planar3R_ssm_interval_audit import connected_regions
        rel = (2/3,)*3
        branches = reliability_region_sets_from_source("goal",None,d["goal"],0,rel)[0]["ssms"]

    def compact(ids):
        if len(checks) >= 80:
            raise RuntimeError("No compact cover among the top 80 subsets")
        cells = connected_regions([candidates[i] for i in ids],branches,model,rel)
        record = dict(names=[names[i] for i in ids],cells=len(cells))
        checks.append(record)
        if len(cells) <= 135:
            record["edges"] = len(polytope_adjacency(cells))
        print(record,flush=True)
        return record.get("edges",edge_limit+1) <= edge_limit

    ids = select(candidates,d["start"],goals,samples,budget,guided,compact if edge_limit else None,design,require_connected)
    if design is not None:
        locked_goal, connected = design.fractions(ids)
        meta["lock_design"] = dict(sha256=design.digest, count=len(records),
                                   goal_fraction=locked_goal, connected_fraction=connected,
                                   weights=dict(volume=1,reachable_goals=1,locked_goal=1,connected=2))
    result = [candidates[i] for i in ids]
    meta.update(require_connected=require_connected, guidance=info, selected=[names[i] for i in ids], inset_radians=margin,
                graph_checks=checks, selection_seconds=time.perf_counter()-began,
                retained_seed_centers=[result[k].contains(seeds[int(names[i].split("_")[1])])
                                       for k,i in enumerate(ids) if i in guided],
                parent_budget=budget, faces=[len(p.b) for p in result],
                generation_seconds=meta["generation_seconds"]+info["extra_s"],
                generation_peak_rss_kib=max(meta["generation_peak_rss_kib"],info["peak_kib"]))
    save_iris_checkpoint(output/backend/path.name,result,meta)
    print(scene,backend,meta["selected"],flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--budget",type=int,default=6)
    parser.add_argument("--margin",type=float,default=.04)
    parser.add_argument("--edge-limit",type=int,default=0,
                        help="Check at most 80 top subsets, with at most 135 cells before adjacency")
    parser.add_argument("--require-connected", action="store_true", help="Keep only parents in the nominal start component")
    parser.add_argument("--lock-aware", action="store_true", help="Score safe locked goals and slice connectivity")
    parser.add_argument("--reuse",type=Path,help="Previous pilot containing matched seed inflations")
    parser.add_argument("--scenes",nargs="+",default=PILOTS)
    parser.add_argument("--worker",nargs=2,help=argparse.SUPPRESS)
    a = parser.parse_args()
    if a.worker:
        scene,b = a.worker
        inflate(scene,b,a.source,a.output/"seeds"/b/f"{scene}.npz")
        return
    if not 2 <= a.budget <= 8 or not 0 < a.margin < np.pi:
        parser.error("Use a budget from 2 to 8 and a positive inset")
    if a.edge_limit < 0:
        parser.error("Invalid edge limit")
    cfg = dict(source=str(a.source),budget=a.budget,margin=a.margin,design_seed=192734,
               edge_limit=a.edge_limit, reuse=str(a.reuse) if a.reuse else None)
    if a.require_connected:
        cfg["require_connected"] = True
    if a.lock_aware:
        cfg["lock_aware"] = True
    a.output.mkdir(parents=True,exist_ok=True)
    settings = a.output/"settings.json"
    if settings.exists() and json.loads(settings.read_text()) != cfg:
        parser.error("Use a new directory for changed settings")
    write_json(settings,cfg)
    for scene in a.scenes:
        if scene not in {p.stem for p in FROZEN.glob("*_??.json")}:
            parser.error("Unknown frozen scene")
        for b in ("np2","zo"):
            path = a.output/"seeds"/b/f"{scene}.npz"
            path.parent.mkdir(parents=True,exist_ok=True)
            (a.output/b).mkdir(exist_ok=True)
            if not path.exists() and a.reuse:
                import shutil
                cached = a.reuse/"seeds"/b/path.name
                shutil.copyfile(cached,path)
                shutil.copyfile(cached.with_suffix(".log"),path.with_suffix(".log"))
            if not path.exists():
                run_worker([sys.executable,"-B","-u","-m","scripts.planar3R_vcc_guided",
                            str(a.source),str(a.output),"--worker",scene,b],path.with_suffix(".log"))
        for b in ("np2","zo"):
            _, m = load_iris_checkpoint(a.output/"seeds"/b/f"{scene}.npz")
            if b == "np2":
                first = m
            elif first["seeds"] != m["seeds"] or first["settings"] != m["settings"]:
                raise ValueError("Backend inputs differ")
        for b in ("np2","zo"):
            combine(scene,b,a.source,a.output,a.budget,a.margin,a.edge_limit,a.lock_aware,a.require_connected)


if __name__ == "__main__":
    main()
