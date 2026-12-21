"""Frozen 3R paired benchmark with equal joint failure probabilities."""
import argparse
import json
import math
import os
import resource
import signal
import time
from itertools import product
from pathlib import Path
from unittest.mock import patch

import numpy as np

from gcs.linear import LinearGCS
from scripts.planar3R_collision import is_collision_free, link_points
from scripts.planar3R_gcs_planner import reliability_region_sets_from_source
from scripts.planar3R_obstacle_benchmark import path_metrics, write_json
from scripts.planar3R_obstacle_rerun import FRACTIONS, GAP, METHODS, solve_with_shared_tolerance
from scripts.planar3R_post_failure_planner import plan_after_failure
from scripts.planar3R_recovery_coverage_audit import grid_path
from scripts.planar3R_two_stage_gcs_planner import plan_two_stage

JOINT_RELIABILITIES = (2 / 3,) * 3
GRID_SIZES = (121, 301)
DEFAULT_FALLBACK_SECONDS = 0.5


class FallbackTimeout(Exception):
    pass


def expire(_signum, _frame):
    raise FallbackTimeout


def bounded_fallback(trial, seconds):
    """Search and validate locked-plane grid paths within a shared Linux timer."""
    if trial["status"] != "no_path_in_iris_coverage":
        return
    trial["slice_status"] = trial["status"]
    trial["fallback_status"] = "not_requested" if not seconds else "no_path_found"
    if not seconds:
        return
    start = np.asarray(trial["planning_chart_configuration"])
    offsets = np.asarray(trial["angle_winding_offsets"])
    goals = np.asarray(trial["collision_free_ik_solutions"]) - offsets
    locked = trial["failed_joint"] - 1
    active = [i for i in range(3) if i != locked]
    lengths = np.asarray(trial["link_lengths"])
    obstacles, radius = trial["obstacles"], trial["link_radius"]
    began = time.monotonic()
    old_handler = signal.signal(signal.SIGALRM, expire)
    try:
        signal.setitimer(signal.ITIMER_REAL, seconds)
        for size in GRID_SIZES:
            path = grid_path(start, goals, active, lengths, obstacles, radius, size)
            if path is None:
                continue
            if not np.allclose(path[:, locked], start[locked], rtol=0, atol=1e-9):
                raise RuntimeError("Fallback changed the locked joint")
            error = float(np.linalg.norm(link_points(path[-1], lengths)[-1] - trial["goal_point"]))
            if error > 1e-6:
                raise RuntimeError("Fallback missed the workspace goal")
            samples = 0
            for a, b in zip(path[:-1], path[1:]):
                for fraction in np.linspace(0, 1, 5):
                    if not is_collision_free(a + fraction * (b - a), obstacles, lengths, radius):
                        raise RuntimeError("Fallback path failed collision validation")
                    samples += 1
            if time.monotonic() - began >= seconds:
                raise FallbackTimeout
            trial.update(fallback_grid=size, endpoint_error=error, collision_samples=samples,
                         waypoints=(path + offsets).tolist(),
                         path_length=float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()))
            trial.update(success=True, status="success_grid_fallback", fallback_status="success",
                         message="Validated locked-space grid path (feasible, not length optimized).")
            break
    except FallbackTimeout:
        trial["fallback_status"] = "time_budget_exceeded"
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, old_handler)
        trial["fallback_seconds"] = time.monotonic() - began


def recover(result, checkpoint, goal, fallback_seconds, save, optimize_slice=False):
    trials = result.setdefault("recovery", [])
    if not result["success"]:
        save()
        return
    path = np.asarray(result["waypoints"])
    arc, indices = np.unique(np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))],
                             return_index=True)
    done = {(trial["failed_joint"], trial["progress_fraction"]) for trial in trials}
    for joint, fraction in product((1, 2, 3), FRACTIONS):
        if (joint, fraction) in done:
            continue
        start = [float(np.interp(arc[-1] * fraction, arc, q)) for q in path[indices].T]
        began = time.monotonic()
        trial = plan_after_failure(start, joint, goal, checkpoint_path=checkpoint, optimize_slice=optimize_slice)
        trial.update(progress_fraction=fraction, slice_success=trial["success"],
                     slice_seconds=trial["total_seconds"])
        bounded_fallback(trial, fallback_seconds)
        trial["total_online_seconds"] = time.monotonic() - began
        trials.append(trial)
        save()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--connectivity-map", action="store_true")
    parser.add_argument("--require-goal-sample", action="store_true")
    parser.add_argument("--replay-failures", type=Path, help="Replay both planners on previously unpaired scenes")
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--checkpoints", type=Path, help="Optional shared offline IRIS cache directory")
    parser.add_argument("--fallback-seconds", type=float, default=DEFAULT_FALLBACK_SECONDS)
    subset = parser.add_mutually_exclusive_group()
    subset.add_argument("--limit", type=int, default=30, help="Use a separate output for a smoke run")
    subset.add_argument("--scenes", nargs="+", help="Named pilot scenes in frozen order, with separate output")
    args = parser.parse_args()
    if not math.isfinite(args.fallback_seconds) or args.fallback_seconds < 0 or not 1 <= args.limit <= 30:
        parser.error("Use a finite nonnegative fallback budget and 1 to 30 scenes")
    scenes = []
    for file in sorted(args.source.glob("*.json")):
        data = json.loads(file.read_text())
        if data.get("complete") and set(data.get("methods", {})) == set(METHODS):
            scenes.append(data)
    if len(scenes) != 30:
        raise ValueError("Expected the 30 completed frozen scene JSONs")
    if args.scenes:
        names = set(args.scenes)
        if len(names) != len(args.scenes) or names - {d["scene"] for d in scenes}:
            parser.error("Choose distinct scene names from the frozen batch")
        scenes = [d for d in scenes if d["scene"] in names]
    else:
        scenes = scenes[:args.limit]
    if args.replay_failures:
        def unpaired(scene):
            previous = json.loads((args.replay_failures / (scene["scene"]+".json")).read_text())
            if not previous["complete"]:
                raise ValueError("Finish the original run before replay")
            return not all(m["success"] for m in previous["methods"].values())
        scenes = [scene for scene in scenes if unpaired(scene)]
    checkpoints = args.checkpoints or args.source
    if any(not (checkpoints / (scene["scene"] + ".npz")).is_file() for scene in scenes):
        raise FileNotFoundError("Missing frozen IRIS checkpoints")
    args.output.mkdir(parents=True, exist_ok=True)
    protocol = dict(source=str(args.source), checkpoints=str(checkpoints),
                    scenes=[s["scene"] for s in scenes], joint_failure_probabilities=[1/3]*3,
                    solver="MOSEK", relative_conic_gap=GAP, stage_budgets=[100,150],
                    fallback_seconds=args.fallback_seconds, grid_sizes=list(GRID_SIZES),
                    joint_ids=[1,2,3], progress_fractions=FRACTIONS)
    protocol_file = args.output / "protocol.json"
    if args.connectivity_map:
        protocol["connectivity_map"] = "clipped_ssm_locked_slice_intervals"
    if args.require_goal_sample:
        protocol["require_goal_sample"] = True
    if args.replay_failures:
        protocol["replay_failures"] = str(args.replay_failures)
    if protocol_file.exists() and json.loads(protocol_file.read_text()) != protocol:
        raise ValueError("Output contains a different protocol. Choose a separate output folder.")
    write_json(protocol_file, protocol)
    maps = {}
    with patch.object(LinearGCS, "solveGCS", solve_with_shared_tolerance):
        for index, frozen in enumerate(scenes, 1):
            name = frozen["scene"]
            file = args.output / f"{name}.json"
            checkpoint = checkpoints / f"{name}.npz"
            if file.exists():
                scene = json.loads(file.read_text())
            else:
                scene = {key: val for key, val in frozen.items() if key not in ("methods", "complete")}
                scene.update(methods={}, complete=False, recovery_trials_planned=30)
            if scene["complete"]:
                print(f"SKIP {index}/{len(scenes)} {name}", flush=True)
                continue
            print(f"SCENE {index}/{len(scenes)} {name}", flush=True)
            geometry = {}
            goal = tuple(scene["goal"])
            if goal not in maps:
                maps[goal] = reliability_region_sets_from_source("goal", None, goal, 0, JOINT_RELIABILITIES)[0]["regions"]

            def save():
                write_json(file, scene)

            for method in METHODS:
                if method not in scene["methods"]:
                    began = time.monotonic()
                    result = plan_two_stage(
                        scene["start"], goal, scene["obstacles"], checkpoint_path=checkpoint,
                        union_hulls_only=True, length_only=method == "length_only",
                        joint_reliabilities=JOINT_RELIABILITIES, geometry_cache=geometry,
                        connectivity_map=args.connectivity_map,
                        require_goal_sample=args.require_goal_sample,
                        max_rounded_paths=100, max_rounding_trials=150,
                        stage2_max_rounded_paths=100, stage2_max_rounding_trials=150,
                    )
                    result["plan_wall_seconds"] = time.monotonic() - began
                    if os.environ.get("PLANAR3R_MOSEK_THREADS"):
                        result["mosek_threads"] = int(os.environ["PLANAR3R_MOSEK_THREADS"])
                    if result["success"]:
                        result["path_length"], result["mean_path_reliability"] = path_metrics(result["waypoints"], maps[goal])
                    scene["methods"][method] = result
                    save()
                print(f"NOMINAL {name} {method} {scene['methods'][method]['status']}", flush=True)
            for key in ("hull_targets_sha256", "region_count", "edge_count"):
                first, second = (scene["methods"][method].get(key) for method in METHODS)
                if first != second:
                    raise RuntimeError(f"{name} methods differ in shared geometry field {key}")
            geometry.clear()
            for method in METHODS:
                result = scene["methods"][method]
                recover(result, checkpoint, goal, args.fallback_seconds, save)
                trials = result["recovery"]
                print(f"RECOVERY {name} {method} {sum(t['success'] for t in trials)}/{len(trials)} "
                      f"slice_only={sum(t['slice_success'] for t in trials)}", flush=True)
            scene["complete"] = True
            scene["worker_peak_rss_kib_so_far"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss
            save()
            print(f"COMPLETE {index}/{len(scenes)} {name}", flush=True)


if __name__ == "__main__":
    main()
