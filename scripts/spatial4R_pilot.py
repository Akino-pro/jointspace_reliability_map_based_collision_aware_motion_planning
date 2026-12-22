"""4R matched-graph IRIS-NP pilot. All chart edges are nonperiodic."""
import json
import sys
from pathlib import Path
from time import perf_counter
from unittest.mock import patch

import networkx as nx
import numpy as np
from scripts import spatial4R_model as arm
from scripts.planar3R_ablation_maps import METHODS, partition_masks, face_edges
from scripts.planar3R_ssm_interval_audit import union, overlaps, recovery_intervals
from scripts.planar3R_holdout import (LinearGCS, solve_with_shared_tolerance, load_iris_checkpoint,
                                    FRACTIONS, digest, write_json)
from scripts.ssm_geometry import branch_bounding_box, projection_intervals
from scripts.spatial4R_two_stage_gcs_planner import (build_envelopes, intersect_envelopes,
    project_to_local_ssm, SSM_ARC_SPACING, GEOMETRIC_EPSILON, compare_goal_sets,
    graph_task_fingerprint, hull_targets_fingerprint, scene_metadata)
from scripts.spatial4R_post_failure_planner import plan_after_failure

IK_STARTS = 24


def inputs(folder):
    cfg = json.loads((folder/"cover.json").read_text())
    if "robot" in cfg and cfg["robot"]!=arm.ROBOT_PARAMETER_SET:
        arm.select_robot(cfg["robot"])
    path = folder/cfg["cover"]
    ps,meta = load_iris_checkpoint(path,expected_dimension=4)
    obs = cfg["obstacles"]
    if digest(path)!=cfg["sha256"] or meta["model"]!=scene_metadata(obs):
        raise ValueError("Changed cover or robot")
    return cfg,path,ps,obs,np.array(cfg["start"]),np.array(cfg["goal"])


def masks(ps,branches,obs,*,model=arm,trace_step=None):
    if trace_step is None:
        trace_step = model.SSM_TRACE_STEP
    def free(q):
        return model.collision_free(q,obs)
    kin,safe = [[[] for _ in range(len(model.A))] for _ in range(2)]
    for branch in branches:
        for j,pair in enumerate(branch_bounding_box(branch)):
            kin[j].extend(projection_intervals(*pair))
        ids = np.flatnonzero([free(q) for q in branch])
        if not len(ids):
            continue
        jumps = np.linalg.norm(np.diff(branch,axis=0),axis=1)>2*trace_step
        gaps = (np.diff(ids)!=1) | jumps[ids[:-1]]
        for run in np.split(ids,np.flatnonzero(gaps)+1):
            for j,col in enumerate(branch[run].T):
                safe[j].append((col.min(),col.max()))
    reach = recovery_intervals(branches,ps,{},list(overlaps(ps)),clip=True,
                               free=free,step=trace_step)
    return list(map(union,kin)),list(map(union,safe)),reach


def task_branches(cfg,ps,goal):
    branches,trace = arm.compute_ssms(goal,reference=cfg["reference"])
    if cfg.get("refine_faces"):
        from scripts.spatial4R_pilot_boundary import refine_faces
        trace["before_refinement"] = sum(map(len,branches))
        branches = [refine_faces(b,ps,goal) for b in branches]
        trace["after_refinement"] = sum(map(len,branches))
    return branches,trace


def geometry(folder):
    cfg,path,ps,obs,start,goal = inputs(folder)
    t = perf_counter()
    branches,trace = task_branches(cfg,ps,goal)
    if not branches:
        raise ValueError("No traced branch")
    trace_s = perf_counter()-t
    intervals = masks(ps,branches,obs)
    map_s = perf_counter()-t-trace_s
    regions = partition_masks(ps,*intervals,arm.reliability_lookup([.75]*4),box_limit=12000)
    print("Refinement",len(regions),flush=True)
    if not 0<len(regions)<=1100:
        raise ValueError("Pilot node limit")
    edges = face_edges(regions)
    graph = nx.Graph()
    graph.add_nodes_from(range(len(regions)))
    graph.add_edges_from(edges)
    keep = sorted(set().union(*(nx.node_connected_component(graph,i)
                                for i,p in enumerate(regions) if p.contains(start))))
    idx = {v:i for i,v in enumerate(keep)}
    regions = [regions[i] for i in keep]
    edges = [(idx[i],idx[j]) for i,j in edges if i in idx and j in idx]
    if not regions or len(edges)>5000:
        raise ValueError(f"Check connectivity or edge budget: {len(regions)}, {len(edges)}")
    env = build_envelopes(branches,GEOMETRIC_EPSILON,arc_spacing=SSM_ARC_SPACING,
                          refine_sample=lambda q:arm.refine_ik(q,goal))
    targets = [a for a in intersect_envelopes(env,regions)
               if any(regions[a["region"]].contains(q) and arm.collision_free(q,obs)
                      and np.linalg.norm(arm.position(q)-goal)<1e-7 for q in env[a["envelope"]].samples)]
    if not targets:
        raise ValueError("No valid sampled target")
    stats = dict(trace=trace,trace_s=trace_s,map_s=map_s,nodes=len(regions),edges=len(edges),
                 targets=len(targets),geometry_sha256=graph_task_fingerprint(regions,edges,start,
                 [1.]*len(regions),goal.tolist()),target_sha256=hull_targets_fingerprint(targets),
                 setup_s=perf_counter()-t)
    print(stats,flush=True)
    return stats,regions,edges,env,targets,intervals


def tuned(self,rounding,preprocessing,verbose):
    if self.regions[0].ambient_dimension()==4:
        self.retain_rounded_results = False
        preprocessing = False
        # Solve small rounded restrictions more tightly than the large relaxation.
        from pydrake.solvers import MosekSolver, SolverOptions
        opts = SolverOptions()
        opts.SetOption(MosekSolver.id(),"MSK_IPAR_NUM_THREADS",2)
        for key in ("REL_GAP","PFEAS","DFEAS"):
            opts.SetOption(MosekSolver.id(),"MSK_DPAR_INTPNT_CO_TOL_"+key,1e-9)
        self.options.restriction_solver = MosekSolver()
        self.options.restriction_solver_options = opts
    return solve_with_shared_tolerance(self,rounding,preprocessing,verbose)


def solve(folder, *, methods=METHODS, budget=(100,150), filename="nominal.json",
          rounding_seeds=(0,0), epsilon=.01):
    if not np.isfinite(epsilon) or epsilon <= 0:
        raise ValueError("Expected a positive finite epsilon")
    cfg,path,ps,obs,start,goal = inputs(folder)
    stats,regions,edges,env,targets,intervals = geometry(folder)
    settings = dict(max_rounded_paths=budget[0],max_rounding_trials=budget[1],solver_backend="mosek",
                    mosek_solve_form="primal",retain_rounded_results=False)
    first_seed, second_seed = rounding_seeds
    first_settings = dict(settings, rounding_seed=first_seed)
    second_settings = dict(settings, rounding_seed=second_seed)
    task = dict(id=dict(type="position_3D",goal=goal.tolist()), dimension=3,
                residual=lambda q:arm.position(q)-goal,jacobian=arm.jacobian)
    data = dict(stats=stats,methods={},cover_sha256=cfg["sha256"],ik_starts=IK_STARTS,
                failure_probabilities=[.25]*4,epsilon=epsilon,relative_gap=1e-4,restriction_tolerance=1e-9)
    for name in methods:
        t = perf_counter()
        weights = [1. if name=="length" else epsilon+1-r.scores[name] for r in regions]
        with patch.object(LinearGCS,"solveGCS",tuned):
            m = compare_goal_sets(regions,edges,start,targets,env,weights,first_settings,second_settings,task,
                lambda p,e,r:project_to_local_ssm(p,e,r,goal,obs,arm.LINK_RADIUS,
                    position=arm.position,collision_free=lambda q:arm.collision_free(q,obs)),
                lambda p:arm.validate_path(p,obs),union_hulls=True)["union_hull_baseline"]
        m["query_s"] = perf_counter()-t
        if m["hull_targets_sha256"]!=stats["target_sha256"]:
            raise ValueError("Changed targets")
        if m["success"]:
            q = np.asarray(m["waypoints"])
            m["length"] = float(np.linalg.norm(np.diff(q,axis=0),axis=1).sum())
            if not arm.validate_path(q,obs,spacing=.002)[0]:
                raise ValueError("Nominal collision")
        print(name,m["status"],m["query_s"],flush=True)
        data["methods"][name] = m
        write_json(folder/filename,data)


if __name__=="__main__":
    solve(Path(sys.argv[1]))
