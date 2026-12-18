"""Replay failed 3R pairs with topology and full solver diagnostics."""
import argparse
import json
from pathlib import Path
from unittest.mock import patch

import networkx as nx
from pydrake.solvers import CommonSolverOption, MosekSolver, SolverOptions

from gcs.linear import LinearGCS
from scripts import planar3R_two_stage_gcs_planner as planner

parser = argparse.ArgumentParser()
parser.add_argument("scene")
parser.add_argument("method", choices=["length_only", "reliability"])
parser.add_argument("solver", choices=["mosek", "clarabel"])
parser.add_argument("--relaxed-gap", action="store_true")
args = parser.parse_args()
root = Path("results/planar3r/obstacle_benchmark")
out = Path("results/planar3r/obstacle_failure_diagnostics")
out.mkdir(exist_ok=True)
scene = json.loads((root / f"{args.scene}.json").read_text())
original = planner.solve_target_sets
solve_graph = LinearGCS.solveGCS
calls = []


def trace_graph(self, *a, **kw):
    options = self.options.solver_options or SolverOptions()
    options.SetOption(CommonSolverOption.kPrintToConsole, 1)
    if args.relaxed_gap:
        options.SetOption(MosekSolver.id(), "MSK_DPAR_INTPNT_CO_TOL_REL_GAP", 1e-4)
    self.options.solver_options = options
    return solve_graph(self, *a, **kw)


def trace_solve(regions, edges, start, targets, weights, **kwargs):
    graph = nx.DiGraph()
    graph.add_nodes_from(range(len(regions)))
    graph.add_edges_from((int(tuple(edge)[0]), int(tuple(edge)[1])) for edge in edges)
    sources = [i for i, region in enumerate(regions) if region.contains(start)]
    reachable = set(sources)
    for source in sources:
        reachable.update(nx.descendants(graph, source))
    topology = dict(regions=len(regions), edges=len(edges), sources=sources,
                    reachable_regions=len(reachable), targets=len(targets),
                    reachable_targets=sum(any(i in reachable for i in target.get("regions", [target["region"]]))
                                          for target in targets))
    calls.append(topology)
    print("TOPOLOGY", json.dumps(topology), flush=True)
    kwargs["solver_backend"] = args.solver
    return original(regions, edges, start, targets, weights, **kwargs)


with patch.object(planner, "solve_target_sets", trace_solve), patch.object(LinearGCS, "solveGCS", trace_graph):
    result = planner.plan_two_stage(
        scene["start"], scene["goal"], scene["obstacles"], checkpoint_path=root / f"{args.scene}.npz",
        union_hulls_only=True, length_only=args.method == "length_only",
        max_rounded_paths=100, max_rounding_trials=150,
        stage2_max_rounded_paths=100, stage2_max_rounding_trials=150,
    )
result["diagnostic_topology"] = calls
tag = args.solver + ("_relaxed_gap" if args.relaxed_gap else "")
(out / f"{args.scene}_{args.method}_{tag}.json").write_text(json.dumps(result, indent=2))
print("FINAL", result["status"], result["success"], flush=True)
