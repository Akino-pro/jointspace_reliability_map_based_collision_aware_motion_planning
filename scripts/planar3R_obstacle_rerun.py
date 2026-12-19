"""Re-run frozen planar 3R scenes at the common MOSEK gap tolerance."""
import argparse
import json
import os
import time
from itertools import product
from pathlib import Path
from unittest.mock import patch

import numpy as np
from pydrake.solvers import MosekSolver, SolverOptions

from gcs.linear import LinearGCS
from scripts.planar3R_gcs_planner import reliability_region_sets_from_source
from scripts.planar3R_obstacle_benchmark import path_metrics, write_json
from scripts.planar3R_post_failure_planner import plan_after_failure
from scripts.planar3R_two_stage_gcs_planner import plan_two_stage


GAP = 1e-4
FRACTIONS = [i / 11 for i in range(1, 11)]
METHODS = ("reliability", "length_only")
ORIGINAL_SOLVE = LinearGCS.solveGCS


def solve_with_shared_tolerance(self, *args, **kwargs):
    solver = MosekSolver()
    if not solver.available() or not solver.enabled():
        raise RuntimeError("The formal rerun requires MOSEK")
    options = self.options.solver_options or SolverOptions()
    options.SetOption(solver.id(), "MSK_DPAR_INTPNT_CO_TOL_REL_GAP", GAP)
    if os.environ.get("PLANAR3R_MOSEK_THREADS"):
        options.SetOption(solver.id(), "MSK_IPAR_NUM_THREADS", int(os.environ["PLANAR3R_MOSEK_THREADS"]))
    self.options.solver = solver
    self.options.solver_options = options
    return ORIGINAL_SOLVE(self, *args, **kwargs)


def run_recovery(result, checkpoint, goal, save):
    trials = result.setdefault("recovery", [])
    if not result["success"]:
        save()
        return
    path = np.asarray(result["waypoints"])
    arc = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    # Deduplicate zero-length waypoint segments before interpolation.
    arc, indices = np.unique(arc, return_index=True)
    previous = {(r["failed_joint"], r["progress_fraction"]) for r in trials}
    for joint, fraction in product((1, 2, 3), FRACTIONS):
        if (joint, fraction) in previous:
            continue
        configuration = [float(np.interp(arc[-1] * fraction, arc, q))
                         for q in path[indices].T]
        trial = plan_after_failure(configuration, joint, goal, checkpoint_path=checkpoint)
        trial["progress_fraction"] = fraction
        trials.append(trial)
        save()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    source_scenes = []
    for file in sorted(args.source.glob("*.json")):
        scene = json.loads(file.read_text(encoding="utf-8"))
        if isinstance(scene, dict) and "methods" in scene:
            source_scenes.append(scene)
    if len(source_scenes) != 30 or any(set(scene["methods"]) != set(METHODS) for scene in source_scenes):
        raise ValueError("Expected all 30 frozen formal scenes and both original methods")
    args.output.mkdir(parents=True, exist_ok=True)
    write_json(args.output / "protocol.json", dict(
        source=str(args.source), scenes=[s["scene"] for s in source_scenes],
        solver="MOSEK", relative_conic_gap_tolerance=GAP,
        stage_budgets=[100, 150], failure_progress_fractions=FRACTIONS,
        failure_joint_ids=[1, 2, 3], planned_recovery_trials_per_method_scene=30,
    ))
    goal = source_scenes[0]["goal"]
    scoring = reliability_region_sets_from_source("goal", None, goal, 0)[0]["regions"]
    batch_start = time.monotonic()
    with patch.object(LinearGCS, "solveGCS", solve_with_shared_tolerance):
        for index, scene in enumerate(source_scenes, 1):
            began = time.monotonic()
            name = scene["scene"]
            checkpoint = args.source / f"{name}.npz"
            path = args.output / f"{name}.json"
            if path.exists():
                report = json.loads(path.read_text(encoding="utf-8"))
            else:
                report = {key: val for key, val in scene.items() if key != "methods"}
                report.update(methods={}, recovery_trials_planned=30, solver_relative_gap=GAP)
            save = lambda: write_json(path, report)
            print(f"SCENE {index}/30 {name}", flush=True)
            for method in METHODS:
                if method not in report["methods"]:
                    result = plan_two_stage(
                        scene["start"], scene["goal"], scene["obstacles"], checkpoint_path=checkpoint,
                        union_hulls_only=True, length_only=method == "length_only",
                        max_rounded_paths=100, max_rounding_trials=150,
                        stage2_max_rounded_paths=100, stage2_max_rounding_trials=150,
                    )
                    for key in ("graph_task_sha256", "hull_targets_sha256"):
                        original = scene["methods"][method].get(key)
                        if original is not None and result.get(key) != original:
                            raise RuntimeError(f"{name}/{method} changed frozen {key}")
                    if result["success"]:
                        result["path_length"], result["mean_path_reliability"] = path_metrics(
                            result["waypoints"], scoring
                        )
                    report["methods"][method] = result
                    save()
                    print(f"NOMINAL {name} {method} {result['status']}", flush=True)
            for method, result in report["methods"].items():
                run_recovery(result, checkpoint, scene["goal"], save)
                recovered = sum(trial["success"] for trial in result["recovery"])
                print(f"RECOVERY {name} {method} {recovered}/{len(result['recovery'])}", flush=True)
            report["scene_seconds"] = time.monotonic() - began
            report["complete"] = True
            save()
            print(f"COMPLETE {index}/30 {name} {report['scene_seconds']:.1f}s "
                  f"batch_elapsed={time.monotonic() - batch_start:.1f}s", flush=True)


if __name__ == "__main__":
    main()
