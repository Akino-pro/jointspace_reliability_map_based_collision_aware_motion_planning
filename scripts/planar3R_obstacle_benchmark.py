"""Run paired planar 3R obstacle experiments with incremental JSON results."""
import argparse
import json
from itertools import product
from pathlib import Path

import numpy as np

from scripts.planar3R_collision import is_collision_free
from scripts.planar3R_drake_iris import generate_iris_regions
from scripts.planar3R_gcs_planner import GOAL_POINT, reliability_region_sets_from_source
from scripts.planar3R_post_failure_planner import plan_after_failure
from scripts.planar3R_two_point_ssm_views import compute_ssms_for_target
from scripts.planar3R_two_stage_gcs_planner import plan_two_stage


def write_json(path, value):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False), encoding="utf-8")
    temporary.replace(path)


def make_obstacles(shape, layout, seed):
    rng = np.random.default_rng(seed)
    centers = {"offset": [(0.76, 1.02)], "direct": [(0.82, 0.82)],
               "passage": [(0.81, 1.08), (1.08, 0.81)]}[layout]
    obstacles = []
    for center in centers:
        position = (np.asarray(center) + rng.uniform(-.035, .035, 2)).tolist()
        size = float(rng.uniform(.12, .16))
        if shape == "circle":
            obstacles.append(dict(type=shape, center=position, radius=size))
        else:
            obstacles.append(dict(type=shape, center=position, size=[2 * size, 1.55 * size],
                                  angle=float(rng.uniform(-np.pi, np.pi))))
    return obstacles


def path_metrics(path, cells):
    path = np.asarray(path)
    lengths = np.linalg.norm(np.diff(path, axis=0), axis=1)
    total = float(lengths.sum())
    if total == 0:
        return total, None
    boundaries = np.unique(np.array([[cell[k] for k in ("lower", "upper")]
                                      for cell in cells]).reshape(-1, 3), axis=0)
    integral = 0.0
    for start, end, length in zip(path[:-1], path[1:], lengths):
        if length <= 1e-12:
            continue
        delta = end - start
        active = np.abs(delta) > 1e-12
        crossings = ((boundaries[:, active] - start[active]) / delta[active]).ravel()
        times = np.unique(np.r_[0.0, crossings[(crossings > 0) & (crossings < 1)], 1.0])
        for left, right in zip(times[:-1], times[1:]):
            point = start + delta * ((left + right) / 2)
            values = [cell["reliability"] for cell in cells
                      if np.all(point >= cell["lower"] - 1e-8)
                      and np.all(point <= cell["upper"] + 1e-8)]
            if not values:
                raise ValueError("Path point is outside the scoring partition")
            integral += length * (right - left) * max(values)
    return total, float(integral / total)


def recover(result, checkpoint, goal, length_only):
    if not result.get("success"):
        return []
    path = np.asarray(result["waypoints"])
    progress = np.r_[0., np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
    records = []
    for joint, fraction in product((1, 2, 3), (.25, .5, .75)):
        configuration = [float(np.interp(progress[-1] * fraction, progress, axis))
                         for axis in path.T]
        report = plan_after_failure(configuration, joint, goal, checkpoint_path=checkpoint)
        report.update(progress_fraction=fraction, objective="length_only" if length_only else "reliability")
        records.append(report)
    return records


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--pilot", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    start = json.loads(Path("results/planar3r/iris_path.json").read_text())["waypoints"][0]
    goal = list(GOAL_POINT)
    goal_samples = np.vstack(compute_ssms_for_target(*goal, seed=0))
    scoring_cells = reliability_region_sets_from_source("goal", None, goal, 0)[0]["regions"]
    strata = list(product(("circle", "rectangle"), ("offset", "direct", "passage")))
    count = 1 if args.pilot else 5
    if args.pilot:
        strata = [("rectangle", "passage"), ("circle", "direct")]
    for group, (shape, layout) in enumerate(strata):
        admitted = 0
        rejected = []
        for attempt in range(100):
            seed = (100 if args.pilot else 30000) + 1000 * group + attempt
            obstacles = make_obstacles(shape, layout, seed)
            if (not is_collision_free(start, obstacles, link_radius=.02)
                    or not any(is_collision_free(q, obstacles, link_radius=.02) for q in goal_samples)):
                rejected.append(seed)
                write_json(args.output / f"{shape}_{layout}_rejections.json", rejected)
                continue
            scene = f"{shape}_{layout}_{admitted + 1:02d}"
            print(f"SCENE {scene} seed={seed}", flush=True)
            checkpoint = args.output / f"{scene}.npz"
            if not checkpoint.exists():
                generate_iris_regions(18, checkpoint, obstacles=obstacles)
            report_path = args.output / f"{scene}.json"
            scene_report = (json.loads(report_path.read_text()) if report_path.exists() else
                            dict(scene=scene, seed=seed, shape=shape, layout=layout, start=start,
                                 goal=goal, obstacles=obstacles, methods={}))
            for method, length_only in [("reliability", False), ("length_only", True)]:
                if method in scene_report["methods"]:
                    continue
                paths, trials = (30, 50) if args.pilot else (100, 150)
                result = plan_two_stage(start, goal, obstacles, checkpoint_path=checkpoint,
                                        union_hulls_only=True, length_only=length_only,
                                        max_rounded_paths=paths, max_rounding_trials=trials,
                                        stage2_max_rounded_paths=paths, stage2_max_rounding_trials=trials)
                if result.get("success"):
                    result["path_length"], result["mean_path_reliability"] = path_metrics(
                        result["waypoints"], scoring_cells
                    )
                scene_report["methods"][method] = result
                write_json(report_path, scene_report)
                print(f"NOMINAL {scene} {method} success={result.get('success')}", flush=True)
            methods = scene_report["methods"]
            for method, result in methods.items():
                if "recovery" in result:
                    continue
                result["recovery"] = recover(result, checkpoint, goal, method == "length_only")
                write_json(report_path, scene_report)
                success = sum(trial["success"] for trial in result["recovery"])
                print(f"RECOVERY {scene} {method} {success}/9", flush=True)
            admitted += 1
            if admitted == count:
                break
        if admitted != count:
            raise RuntimeError(f"Only {admitted} scenes passed screening for {shape}/{layout}")


if __name__ == "__main__":
    main()
