"""Paired geometric diagnostics only. No path optimization or checkpoint edits."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import resource
import sys
import time

import networkx as nx
import numpy as np
from pydrake.common import RandomGenerator
from pydrake.geometry.optimization import VPolytope

from scripts.planar3R_gcs_planner import reliability_region_sets_from_source
from scripts.planar3R_iris_regions import load_iris_checkpoint, polytope_adjacency
from scripts.planar3R_obstacle_benchmark import write_json
from scripts.planar3R_post_failure_planner import slice_regions
from scripts.planar3R_recovery_coverage_audit import free_centers
from scripts.planar3R_two_stage_gcs_planner import plan_two_stage
from scripts.planar3R_two_point_ssm_views import refine_ik_configuration
from scripts.planar3R_vcc_batch import NP, ROOT, PILOTS, covered, run_worker
from scripts.planar3R_vcc_probe import make_checker


def component(regions, point):
    graph = nx.Graph()
    graph.add_nodes_from(range(len(regions)))
    graph.add_edges_from(polytope_adjacency(regions))
    indices = set()
    for i, region in enumerate(regions):
        if region.contains(point):
            indices.update(nx.node_connected_component(graph, i))
    return [regions[i] for i in sorted(indices)]


def lock_counts(regions, scene, records=None):
    eligible = connected = 0
    for name, method in scene["methods"].items():
        for t in method["recovery"]:
            if not t.get("collision_free_ik_solutions"):
                continue
            eligible += 1
            j = t["failed_joint"] - 1
            q = np.asarray(t["planning_chart_configuration"])
            goals = np.asarray(t["collision_free_ik_solutions"]) - t["angle_winding_offsets"]
            slices = slice_regions(regions, j+1, q[j])
            reachable = component(slices, np.delete(q,j))
            active_goals = np.delete(goals, j, axis=1)
            hit = bool(covered(reachable, active_goals).any())
            connected += int(hit)
            if records is not None:
                records.append(dict(method=name, joint=j+1, fraction=t["progress_fraction"],
                                    start_covered=bool(reachable),
                                    goal_covered=bool(covered(slices, active_goals).any()),
                                    connected=hit))
    return eligible, connected


def audit(folder, scene, backend, seed, samples):
    started = time.perf_counter()
    ref = ROOT / "formal_connected_v1/np" / f"{scene}.json"
    d = json.loads(ref.read_text())
    path = (NP if backend == "np" else folder/backend) / f"{scene}.npz"
    regions, meta = load_iris_checkpoint(path)
    model = meta["model"]
    if not d["complete"] or model != load_iris_checkpoint(NP/path.name)[1]["model"]:
        raise ValueError("Incompatible evaluation scene")
    checker = make_checker(model)

    def free(q):
        return free_centers(q, np.array(model["link_lengths"]), model["obstacles"], model["link_radius"])

    points = np.random.default_rng(seed).uniform(-np.pi, np.pi, (samples,3))
    mask = free(points)
    drake = np.array([checker.CheckConfigCollisionFree(q) for q in points[:500]])
    admitted = covered(regions, points)
    bad = points[admitted & ~mask]
    generator = RandomGenerator(seed+1)
    localized, vertices = [], []
    for region in regions:
        poly = region.to_drake()
        vertices.extend(VPolytope(poly).vertices().T)
        q = poly.ChebyshevCenter()
        for _ in range(1000):
            q = poly.UniformSample(generator, q, mixing_steps=20)
            localized.append(q)
    local = np.asarray(localized)
    bad_local = local[~free(local)]
    vertices = np.array(vertices)
    bad_vertices = vertices[~free(vertices)]
    witnesses = np.vstack((bad,bad_local,bad_vertices))
    rel = (2/3,)*3
    ssms = reliability_region_sets_from_source("goal",None,d["goal"],0,rel)[0]["ssms"]
    goals = np.array([q for branch in ssms for x in branch
                      if (q := refine_ik_configuration(x,*d["goal"])) is not None])
    goals = goals[free(goals)]
    reachable = component(regions,np.array(d["start"]))
    locks = []
    eligible, connected = lock_counts(regions,d,locks)
    report = plan_two_stage(d["start"], d["goal"], d["obstacles"], checkpoint_path=path,
                            joint_reliabilities=rel, connectivity_map=True, geometry_only=True,
                            union_hulls_only=True, require_goal_sample=True)
    faces = [len(p.b) for p in regions]
    row = dict(scene=scene, backend=backend, regions=len(regions), faces=sum(faces),
               bytes=path.stat().st_size, generation_s=meta.get("generation_seconds"),
               generation_rss_kib=meta.get("generation_peak_rss_kib"),
               samples=samples, seed=seed, free=int(mask.sum()),
               coverage=float((mask & admitted).sum()/mask.sum()),
               unsafe_global=len(bad), local_samples=len(local), unsafe_local=len(bad_local),
               vertices=len(vertices), unsafe_vertices=len(bad_vertices),
               checker_false_free=int((drake & ~mask[:500]).sum()),
               checker_conservative=int((~drake & mask[:500]).sum()),
               start_component=len(reachable), safe_goals=len(goals),
               covered_goals=int(covered(regions,goals).sum()),
               reachable_goals=int(covered(reachable,goals).sum()),
               eligible_locks=eligible, connected_locks=connected,
               starts_covered=sum(t["start_covered"] for t in locks),
               goals_covered=sum(t["goal_covered"] for t in locks),
               both_covered=sum(t["start_covered"] and t["goal_covered"] for t in locks),
               cells=report.get("connected_cell_count"), nodes=report.get("region_count"),
               edges=report.get("edge_count"), targets=report.get("target_set_count"),
               geometry_status=report["status"], audit_s=time.perf_counter()-started,
               audit_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss)
    row["screen_pass"] = bool(not len(witnesses) and not row["checker_false_free"]
                              and row["reachable_goals"] and report["status"]=="geometry_only")
    write_json(folder/"audit"/f"{scene}_{backend}.json",
               dict(metrics=row, faces=faces, locks=locks, collision_examples=witnesses[:10].tolist(),
                    checkpoint_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                    frozen_locks_sha256=hashlib.sha256(ref.read_bytes()).hexdigest()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder",type=Path)
    parser.add_argument("--scenes",nargs="+",default=PILOTS)
    parser.add_argument("--samples",type=int,default=50000)
    parser.add_argument("--seed",type=int,default=89001)
    parser.add_argument("--worker",nargs=2,help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.samples < 500 or args.seed < 0:
        parser.error("Need at least 500 samples and a nonnegative seed")
    if args.worker:
        audit(args.folder,*args.worker,args.seed,args.samples)
        return
    out = args.folder/"audit"
    out.mkdir(exist_ok=True)
    rows = []
    for scene in args.scenes:
        for backend in ("np","np2","zo"):
            print(scene,backend,flush=True)
            run_worker([sys.executable,"-B","-u","-m","scripts.planar3R_vcc_audit",str(args.folder),
                        "--samples",str(args.samples),"--seed",str(args.seed),"--worker",scene,backend],
                       out/f"{scene}_{backend}.log")
            row = json.loads((out/f"{scene}_{backend}.json").read_text())["metrics"]
            rows.append(row)
            with (out/"metrics.csv").open("w",newline="") as stream:
                writer = csv.DictWriter(stream,fieldnames=list(row))
                writer.writeheader()
                writer.writerows(rows)
    if not all(r["screen_pass"] for r in rows):
        raise SystemExit("Screen failed. Keep these covers out of formal planning.")


if __name__ == "__main__":
    main()
