"""Offline, paired IRIS-NP seed policies on frozen starting covers."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from scripts.planar3R_ablation_audit import sample, score, SIZES, locked_joint_ik, grid_path
from scripts.planar3R_holdout import (digest, load_iris_checkpoint, save_iris_checkpoint, targets,
                                     covered, free_centers, shrink, screen, write_json)
from scripts.planar3R_collision import is_collision_free
from scripts.planar3R_lock_design import LockDesign

SOURCE = Path("results/planar3r/heldout_3r_01_start")
BUDGETS = [8,12,16,24]
SEEDS = dict(design=791341, evaluation=961342, pool=791343, audit=791344)
CONFIG = dict(budgets=BUDGETS,seeds=SEEDS,source=digest(SOURCE/"protocol.json"),
              policies={"A":"fixed","B":"free","C":"goal/free","D":"gap/goal/free"},
              inset=.04,per_stratum=32,grid_sizes=list(SIZES),pool=32768,
              audit_global=500000,audit_local_per_parent=1000,attempt_limit=80)


def inputs(scene):
    src = SOURCE/scene["scene"]
    info = json.loads((src/"audit.json").read_text())
    if not info["passed"] or info["files"]["base"]["sha256"]!=digest(src/"base.npz"):
        raise ValueError("Base checkpoint mismatch")
    ps,meta = load_iris_checkpoint(src/"base.npz")
    if meta["model"]["obstacles"] != scene["obstacles"]:
        raise ValueError("Scene mismatch")
    return ps,meta["model"]


def make_samples(folder,scene,parents,model,eval_only=False,repeat_seed=None,design_only=False):
    lengths = np.array(model["link_lengths"])
    obs,radius = model["obstacles"],model["link_radius"]
    configs = set()
    if eval_only and repeat_seed is None:
        configs.update(tuple(r["q"]) for r in json.loads((folder/"design.json").read_text())["rows"])
    groups = ("evaluation",) if eval_only else ("design","evaluation")
    for group in (("design",) if design_only else groups):
        t = perf_counter()
        rows = []
        for kind,q,j in sample(scene,model,parents,CONFIG["per_stratum"],repeat_seed or SEEDS[group]):
            if group=="design":
                configs.add(tuple(q))
            elif tuple(q) in configs:
                raise ValueError("Sample overlap")
            sol,deg = locked_joint_ik(scene["goal"],j+1,q[j],lengths)
            if deg:
                raise ValueError("Degenerate lock")
            goals = [x for x in sol if is_collision_free(x,obs,lengths,radius)]
            row = dict(kind=kind,joint=j+1,q=q.tolist(),goals=[x.tolist() for x in goals],grid=False)
            if goals:
                for n in SIZES:
                    path = grid_path(q,goals,[k for k in range(3) if k!=j],lengths,obs,radius,n)
                    if path is not None:
                        if not np.allclose(path[:,j],q[j],rtol=0,atol=1e-8):
                            raise ValueError("Lock changed")
                        row.update(grid=True,size=n)
                        if group=="design":
                            row["path"] = path.tolist()
                        break
            rows.append(row)
        write_json(folder/f"{group}.json",dict(rows=rows,seconds=perf_counter()-t))
        print(group,len(rows),sum(r["grid"] for r in rows),flush=True)


def distance(points,p):
    """Lower bound on distance to p from its largest normalized face violation."""
    return ((points @ p.A.T-p.b)/np.linalg.norm(p.A,axis=1)).max(axis=1)


def path_pool(rows):
    pieces,ids = [],[]
    for i,r in enumerate(rows):
        if r["grid"]:
            path = np.asarray(r["path"])
            pieces.append(path)
            ids.extend([i]*len(path))
    return np.vstack(pieces), np.asarray(ids)


class Pool:
    def __init__(self,points,model):
        self.points = np.asarray(points)
        ok = free_centers(self.points,np.array(model["link_lengths"]),model["obstacles"],
                          model["link_radius"]+.022)
        self.values = np.where(ok,np.inf,-np.inf)

    def add(self,p):
        self.values = np.minimum(self.values,distance(self.points,p))

    def exclude(self,q):
        self.values[np.sum((self.points-q)**2,axis=1)<.055**2] = -np.inf

    def choose(self):
        i = self.values.argmax()
        if self.values[i]>1e-5:
            return self.points[i]
        return None


def grow(folder,scene,base,model,policy,plant,context,options,budgets=BUDGETS):
    from pydrake.geometry.optimization import IrisNp
    from scripts.planar3R_iris_regions import ReliablePolytope

    t = perf_counter()
    rng = np.random.default_rng(SEEDS["pool"]+scene["seed"])
    pools = dict(free=Pool(rng.uniform(-np.pi,np.pi,(CONFIG["pool"],3)),model))
    if policy in ("C","D"):
        pools["goal"] = Pool(targets(scene,model)[0],model)
    design_seconds = 0.
    if policy=="D":
        design = json.loads((folder/"design.json").read_text())
        design_seconds = design["seconds"]
        rows = design["rows"]
        points,ids = path_pool(rows)
        pools["gap"] = Pool(points,model)
    ps = list(base)
    log = []
    for p in ps:
        for pool in pools.values():
            pool.add(p)
    changed = True
    saved = set()
    def save(n):
        save_iris_checkpoint(folder/f"{policy}{n}.npz",ps,dict(model=model,policy=policy,
            budget=n,added_seconds=perf_counter()-t,design_seconds=design_seconds,attempts=log))
        saved.add(n)
        print(policy,n,len(ps),len(log),round(perf_counter()-t,2),flush=True)

    while len(ps)<max(budgets) and len(log)<CONFIG["attempt_limit"]:
        if policy=="D" and changed:
            _,hit = LockDesign(ps,rows).masks(range(len(ps)))
            pools["gap"].values[hit[ids]] = -np.inf
            changed = False
        for key in reversed(pools):
            q = pools[key].choose()
            if q is not None:
                break
        if q is None:
            break
        for pool in pools.values():
            pool.exclude(q)
        record = dict(source=key,q=q.tolist())
        log.append(record)
        plant.SetPositions(context,q)
        try:
            poly = IrisNp(plant,context,options)
        except RuntimeError as exc:
            record.update(status="failed",error=str(exc)[:300])
            continue
        p = shrink(ReliablePolytope(poly.A(),poly.b()),CONFIG["inset"],scene["start"])
        if p is None:
            record.update(status="empty")
            continue
        # Count a region only when it adds sampled support to at least one pool.
        useful = any(np.any((pool.values>1e-5) & (distance(pool.points,p)<-1e-6))
                     for pool in pools.values())
        if not useful and not p.contains(q):
            record.update(status="no_gain")
            continue
        record.update(status="added",retains_seed=bool(p.contains(q)))
        ps.append(p)
        for pool in pools.values():
            pool.add(p)
        changed = True
        if len(ps) in budgets:
            save(len(ps))
    for n in budgets:
        if n not in saved:
            save(n)


def generate(folder,scene,ps,model,policies="BCD",budgets=BUDGETS):
    from scripts.planar3R_drake_iris import build_drake_plant
    from pydrake.geometry.optimization import IrisOptions
    options = IrisOptions()
    options.require_sample_point_is_contained = True
    options.iteration_limit = 5
    options.termination_threshold = -1
    options.relative_termination_threshold = .02
    options.num_collision_infeasible_samples = 100
    options.configuration_space_margin = .02
    options.random_seed = 0
    diagram,plant,_,path = build_drake_plant(model["link_lengths"],model["obstacles"],model["link_radius"])
    try:
        root = diagram.CreateDefaultContext()
        context = plant.GetMyMutableContextFromRoot(root)
        for policy in policies:
            if not (folder/f"{policy}{max(budgets)}.npz").exists():
                grow(folder,scene,ps,model,policy,plant,context,options,budgets)
    finally:
        path.unlink(missing_ok=True)


def checkpoints(folder,scene,base,model,filtered=False):
    if filtered:
        for n in (12,16,24):
            path = folder/f"filtered{n}.npz"
            ps,meta = load_iris_checkpoint(path)
            yield "filtered",n,ps,meta,path
        return
    yield "A",0,base,{},SOURCE/scene["scene"]/"base.npz"
    for n in BUDGETS:
        for key in "BCD":
            path = folder/f"{key}{n}.npz"
            ps,meta = load_iris_checkpoint(path)
            if (meta["model"]!=model or len(ps)>n or len(ps)<len(base)
                or any(not np.array_equal(x.A,y.A) or not np.array_equal(x.b,y.b)
                       for x,y in zip(base,ps))):
                raise ValueError("Changed parents")
            yield key,n,ps,meta,path


def graph(folder,scene,base,model,filtered=False):
    import networkx as nx
    from scripts.planar3R_ablation_maps import common_regions, face_edges
    from scripts.planar3R_gcs_planner import reliability_region_sets_from_source
    from scripts.planar3R_holdout import JOINT_RELIABILITIES
    ssms = reliability_region_sets_from_source("goal",None,scene["goal"],0,JOINT_RELIABILITIES)[0]["ssms"]
    for key,n,ps,meta,path in checkpoints(folder,scene,base,model,filtered):
        dst = folder/f"{key}{n}_graph.json"
        if dst.exists() and json.loads(dst.read_text())["sha256"]==digest(path):
            continue
        t = perf_counter()
        cs = common_regions(ps,ssms,model,JOINT_RELIABILITIES)
        print("cells",key,n,len(cs),flush=True)
        edges = face_edges(cs)
        G = nx.Graph()
        G.add_nodes_from(range(len(cs)))
        G.add_edges_from(edges)
        starts = [i for i,p in enumerate(cs) if p.contains(scene["start"])]
        keep = set().union(*(nx.node_connected_component(G,i) for i in starts))
        if not keep:
            raise ValueError("Lost start")
        result = dict(sha256=digest(path),nodes=len(keep),edges=sum(i in keep for i,j in edges),
                      cells=len(cs),graph_seconds=perf_counter()-t)
        if key=="A":
            old = json.loads((Path("results/planar3r/ablation_3r_01")/scene["scene"]/"result.json").read_text())
            m = old["methods"]["length"]
            if (result["nodes"],result["edges"])!=(m["region_count"],m["edge_count"]):
                raise ValueError("Baseline graph mismatch")
        write_json(dst,result)
        print(key,n,result["nodes"],result["edges"],round(result["graph_seconds"],2),flush=True)


def evaluate(folder,scene,base,model,filtered=False):
    from scripts.planar3R_gcs_planner import reliability_region_sets_from_source
    from scripts.planar3R_holdout import JOINT_RELIABILITIES
    from scripts.planar3R_ssm_interval_audit import recovery_intervals, overlaps
    from collections import Counter
    ssms = reliability_region_sets_from_source("goal",None,scene["goal"],0,JOINT_RELIABILITIES)[0]["ssms"]
    rows = json.loads((folder/"evaluation.json").read_text())["rows"]
    if len(rows)!=CONFIG["per_stratum"]*6:
        raise ValueError("Incomplete sample")
    goals = targets(scene,model)[0]
    cfg = dict(CONFIG,audit_seed=SEEDS["audit"]+scene["seed"])
    if filtered:
        cfg.update(audit_seed=681938+scene["seed"],audit_global=2000000,audit_local_per_parent=5000)
    for key,n,ps,meta,path in checkpoints(folder,scene,base,model,filtered):
        dst = folder/f"{key}{n}_audit.json"
        t = perf_counter()
        safety = screen(ps,model,cfg)
        audit_seconds = perf_counter()-t
        t = perf_counter()
        reach = recovery_intervals(ssms,ps,model,list(overlaps(ps)),clip=True)
        seconds = perf_counter()-t
        goal,actual = LockDesign(ps,rows).masks(range(len(ps)))
        for r,available,exact in zip(rows,goal,actual):
            j = r["joint"]-1
            x = r["q"][j]
            r["pred"] = any(p.contains(r["q"]) and any(lo-1e-8<=x<=hi+1e-8
                            for lo,hi in reach[j][i]) for i,p in enumerate(ps))
            r["exact"] = bool(exact)
            r["covered_goal"] = bool(available)
        missed = [r for r in rows if r["grid"] and not r["pred"]]
        attempts = meta.get("attempts",[])
        sources = Counter(a["source"] for a in attempts if a["status"]=="added")
        result = dict(scene=scene["scene"],policy=key,budget=n,regions=len(ps),sha256=digest(path),
                      sample_sha256=digest(folder/"evaluation.json"),faces=sum(len(p.b) for p in ps),
                      attempts=len(attempts),gap=sources["gap"],goal=sources["goal"],free=sources["free"],
                      added_seconds=meta.get("added_seconds",0.),design_seconds=meta.get("design_seconds",0.),
                      interval_seconds=seconds,audit_seconds=audit_seconds,
                      goal_coverage=float(covered(ps,goals).mean()),**safety,
                      passed=not any(safety[k] for k in ("global_bad","local_bad","vertex_bad")),
                      **score(rows,"pred"),mismatch=sum(r["pred"]!=r["exact"] for r in rows),
                      uncovered=sum(not r["covered_goal"] for r in missed),
                      disconnected=sum(r["covered_goal"] and not r["exact"] for r in missed),
                      joints=[score([r for r in rows if r["joint"]==j],"pred") for j in (1,2,3)],
                      predictions=[int(r["pred"]) for r in rows],
                      exact=[int(r["exact"]) for r in rows])
        write_json(dst,result)
        print(key,n,len(ps),round(result["coverage"],4),result["tp"],result["fp"],result["passed"],flush=True)


def confirm(folder,scene,base,model):
    """Separate follow-up, never use lock labels to remove a region."""
    from pydrake.common import RandomGenerator
    from pydrake.geometry.optimization import VPolytope
    ps,meta = load_iris_checkpoint(folder/"D24.npz")
    rng = np.random.default_rng(381938+scene["seed"])
    generator = RandomGenerator(581938+scene["seed"])
    counts = []
    def free(q):
        return free_centers(q,np.array(model["link_lengths"]),model["obstacles"],model["link_radius"])
    bad = np.zeros(len(ps),dtype=int)
    for _ in range(200):
        q = rng.uniform(-np.pi,np.pi,(10000,3))
        colliding = q[~free(q)]
        for i,p in enumerate(ps):
            bad[i] += int(covered([p],colliding).sum())
    for i,p in enumerate(ps):
        poly = p.to_drake()
        vs = VPolytope(poly).vertices().T
        x = poly.ChebyshevCenter()
        samples = []
        for _ in range(5000):
            x = poly.UniformSample(generator,x,mixing_steps=20)
            samples.append(x)
        counts.append([int(bad[i]),int((~free(np.array(samples))).sum()),int((~free(vs)).sum())])
    rejected = [i for i,c in enumerate(counts) if any(c)]
    write_json(folder/"confirm.json",dict(counts=counts,rejected=rejected))
    if any(i<len(base) for i in rejected):
        raise ValueError("Original cover failed expanded audit")
    print("rejected",rejected,flush=True)
    for n in (12,16,24):
        before,meta = load_iris_checkpoint(folder/f"D{n}.npz")
        selected = [p for i,p in enumerate(before) if i not in rejected]
        save_iris_checkpoint(folder/f"filtered{n}.npz",selected,
                             dict(meta,excluded=[i for i in rejected if i<len(before)]))
    evaluate(folder,scene,base,model,filtered=True)
    graph(folder,scene,base,model,filtered=True)


def repeat(folder,scene,base,model):
    """New lock draw for the fixed base, D12, D16 and safety-filtered D24."""
    from scripts.planar3R_gcs_planner import reliability_region_sets_from_source
    from scripts.planar3R_holdout import JOINT_RELIABILITIES
    from scripts.planar3R_ssm_interval_audit import recovery_intervals, overlaps
    ssms = reliability_region_sets_from_source("goal",None,scene["goal"],0,JOINT_RELIABILITIES)[0]["ssms"]
    seed = 1542341
    folder2 = folder/"repeat"
    folder2.mkdir(exist_ok=True)
    make_samples(folder2,scene,base,model,eval_only=True,repeat_seed=seed)
    rows = json.loads((folder2/"evaluation.json").read_text())["rows"]
    result = {}
    for key in ("A0","filtered12","filtered16","filtered24"):
        path = SOURCE/scene["scene"]/"base.npz" if key=="A0" else folder/f"{key}.npz"
        audit = json.loads((folder/f"{key}_audit.json").read_text())
        if not audit["passed"] or audit["sha256"]!=digest(path):
            raise ValueError("Invalid checkpoint")
        ps,_ = load_iris_checkpoint(path)
        reach = recovery_intervals(ssms,ps,model,list(overlaps(ps)),clip=True)
        goal,actual = LockDesign(ps,rows).masks(range(len(ps)))
        for r in rows:
            j = r["joint"]-1
            x = r["q"][j]
            r[key] = any(p.contains(r["q"]) and any(lo-1e-8<=x<=hi+1e-8
                          for lo,hi in reach[j][i]) for i,p in enumerate(ps))
        result[key] = dict(**score(rows,key),sha256=digest(path),
                           mismatch=sum(int(r[key]!=a) for r,a in zip(rows,actual)),
                           j3=score([r for r in rows if r["joint"]==3],key))
    write_json(folder2/"check.json",dict(seed=seed+scene["seed"],results=result,rows=rows))
    print(scene["scene"],[(k,v["tp"],v["fp"],v["fn"]) for k,v in result.items()])


phases = {"repeat":repeat,"confirm":confirm,"generate":generate,"graph":graph,"evaluate":evaluate}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out",type=Path)
    parser.add_argument("phase")
    parser.add_argument("index",type=int)
    args = parser.parse_args()
    scene = json.loads((SOURCE/"protocol.json").read_text())["scenes"][args.index]
    folder = args.out/scene["scene"]
    folder.mkdir(exist_ok=True,parents=True)
    ps,model = inputs(scene)
    if args.phase in ("samples","resample"):
        if args.index==0:
            write_json(args.out/"protocol.json",CONFIG)
        make_samples(folder,scene,ps,model,args.phase=="resample")
    else:
        if CONFIG!=json.loads((args.out/"protocol.json").read_text()):
            raise ValueError("Protocol changed")
        phases[args.phase](folder,scene,ps,model)


if __name__=="__main__":
    main()
