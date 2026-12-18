"""Audit 3R recovery misses with independent conservative 2D free-space boxes."""
import argparse
import json
from collections import Counter, deque
from pathlib import Path

import numpy as np
from scipy.ndimage import label

from scripts.planar3R_collision import is_collision_free, link_points
from scripts.planar3R_iris_regions import load_iris_checkpoint
from scripts.planar3R_obstacle_benchmark import write_json
from scripts.planar3R_post_failure_planner import slice_regions

GRID_SIZES = (121, 301)


def free_centers(q, lengths, obstacles, padding):
    angles = np.cumsum(q, axis=-1)
    vectors = np.stack((np.cos(angles), np.sin(angles)), axis=-1)
    points = np.concatenate((np.zeros((*q.shape[:-1], 1, 2)),
                             np.cumsum(vectors * lengths[:, None], axis=-2)), axis=-2)
    safe = np.ones(q.shape[:-1], dtype=bool)
    for obstacle in obstacles:
        a = points[..., :-1, :] - obstacle["center"]
        b = points[..., 1:, :] - obstacle["center"]
        if obstacle["type"] == "circle":
            delta = b - a
            t = np.clip(-np.sum(a * delta, axis=-1) / np.sum(delta**2, axis=-1), 0, 1)
            hit = np.sum((a + t[..., None] * delta)**2, axis=-1) <= (obstacle["radius"] + padding)**2
        else:
            c, s = np.cos(obstacle["angle"]), np.sin(obstacle["angle"])
            rotation = np.array([[c, -s], [s, c]])
            a, b = a @ rotation, b @ rotation
            delta = b - a
            half = np.asarray(obstacle["size"]) / 2 + padding
            parallel = np.abs(delta) < 1e-15
            denominator = np.where(parallel, 1.0, delta)
            t0, t1 = (-half - a) / denominator, (half - a) / denominator
            enter = np.max(np.where(parallel, -np.inf, np.minimum(t0, t1)), axis=-1)
            leave = np.min(np.where(parallel, np.inf, np.maximum(t0, t1)), axis=-1)
            hit = (np.maximum(enter, 0) <= np.minimum(leave, 1)) & ~np.any(
                parallel & (np.abs(a) > half), axis=-1
            )
        safe &= ~np.any(hit, axis=-1)
    return safe


def certified_segment(a, b, lengths, obstacles, radius, lever, depth=8):
    midpoint = (a + b) / 2
    bound = float(lever @ np.abs(a - midpoint))
    if is_collision_free(midpoint, obstacles, lengths, link_radius=radius + bound + 1e-10):
        return True
    if not depth or not is_collision_free(midpoint, obstacles, lengths, link_radius=radius):
        return False
    return (certified_segment(a, midpoint, lengths, obstacles, radius, lever, depth - 1)
            and certified_segment(midpoint, b, lengths, obstacles, radius, lever, depth - 1))


def grid_path(start, goals, active, lengths, obstacles, radius, size):
    step = 2 * np.pi / size
    axes = -np.pi + step * (np.arange(size) + 0.5)
    chart = np.broadcast_to(start, (size, size, 3)).copy()
    chart[..., active[0]], chart[..., active[1]] = np.meshgrid(axes, axes, indexing="ij")
    # For any link point, changing q_j by dq_j moves it by at most the
    # remaining chain length times |dq_j|. Enlarge each obstacle by the
    # worst displacement inside the cell to certify the entire cell.
    lever = np.cumsum(lengths[::-1])[::-1]
    padding = radius + step / 2 * lever[active].sum() + 1e-10
    free = free_centers(chart, lengths, obstacles, padding)
    components, _ = label(free)

    def attach(q):
        center = np.clip(np.floor((q[active] + np.pi) / step).astype(int), 0, size - 1)
        choices = []
        for i in range(max(0, center[0] - 2), min(size, center[0] + 3)):
            for j in range(max(0, center[1] - 2), min(size, center[1] + 3)):
                if free[i, j]:
                    choices.append((np.linalg.norm(q - chart[i, j]), (i, j)))
        return [ij for _, ij in sorted(choices)
                if certified_segment(q, chart[ij], lengths, obstacles, radius, lever)]

    sources = attach(start)
    if not sources:
        return None
    reachable = {components[ij] for ij in sources}
    terminals = {}
    for goal in goals:
        for ij in attach(goal):
            if components[ij] in reachable:
                terminals.setdefault(ij, goal)
    if not terminals:
        return None
    queue = deque(sources)
    parents = dict.fromkeys(sources)
    while queue:
        current = queue.popleft()
        if current in terminals:
            path = [terminals[current]]
            cursor = current
            while cursor is not None:
                path.append(chart[cursor].copy())
                cursor = parents[cursor]
            return np.array([start, *reversed(path)])
        i, j = current
        for ni, nj in ((i-1,j), (i+1,j), (i,j-1), (i,j+1)):
            neighbor = (ni, nj)
            if 0 <= ni < size and 0 <= nj < size and free[neighbor] and neighbor not in parents:
                parents[neighbor] = current
                queue.append(neighbor)
    return None


def check_case(trial, original):
    failed = trial["failed_joint"]
    active = [i for i in range(3) if i != failed - 1]
    start = np.asarray(trial["planning_chart_configuration"])
    offsets = np.asarray(trial["angle_winding_offsets"])
    goals = np.asarray(trial["collision_free_ik_solutions"]) - offsets
    lengths = np.asarray(trial["link_lengths"])
    obstacles, radius = trial["obstacles"], trial["link_radius"]
    regions = slice_regions(original, failed, trial["locked_angle"])
    start_covered = any(region.contains(start[active]) for region in regions)
    goal_covered = any(region.contains(q[active]) for q in goals for region in regions)
    if not start_covered and not goal_covered:
        cause = "neither_endpoint_covered"
    elif not start_covered:
        cause = "start_not_covered"
    elif not goal_covered:
        cause = "no_safe_goal_covered"
    else:
        cause = "covered_endpoints_disconnected"
    base = dict(iris_coverage_case=cause, min_grid=None, witness=False)
    for size in GRID_SIZES:
        path = grid_path(start, goals, active, lengths, obstacles, radius, size)
        if path is None:
            continue
        if not np.allclose(path[:, failed-1], start[failed-1], atol=1e-9, rtol=0):
            raise AssertionError("Locked coordinate changed")
        if np.linalg.norm(link_points(path[-1], lengths)[-1] - trial["goal_point"]) > 1e-6:
            raise AssertionError("Path missed the task goal")
        for a, b in zip(path[:-1], path[1:]):
            for u in np.linspace(0, 1, 5):
                if not is_collision_free(a + u * (b-a), obstacles, lengths, radius):
                    raise AssertionError("Path failed collision validation")
        return dict(base, witness=True, min_grid=size, path=(path + offsets).tolist(),
                    path_length=float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()))
    return base


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    totals, reasons = Counter(), Counter()
    scenes = 0
    for file in sorted(args.source.glob("*.json")):
        scene = json.loads(file.read_text())
        if not scene.get("complete"):
            continue
        cases = []
        originals = None
        for method, result in scene["methods"].items():
            for trial in result["recovery"]:
                if trial["status"] != "no_path_in_iris_coverage":
                    continue
                if originals is None:
                    originals, _ = load_iris_checkpoint(trial["iris_checkpoint"])
                case = check_case(trial, originals)
                totals[method, "tested"] += 1
                totals[method, "witnesses"] += case["witness"]
                reasons[method, case["iris_coverage_case"], case["witness"]] += 1
                cases.append(dict(case, method=method, failed_joint=trial["failed_joint"],
                                  progress_fraction=trial["progress_fraction"]))
        write_json(args.output / file.name, dict(scene=scene["scene"], cases=cases))
        scenes += 1
        summary = dict(scenes=scenes, assuming_no_periodic_connections=True,
                       grid_sizes=list(GRID_SIZES),
                       totals={method: {key: totals[method, key] for key in ("tested", "witnesses")}
                               for method in ("reliability", "length_only")},
                       categorized=[dict(method=m, coverage=c, witness=w, count=n)
                                    for (m,c,w),n in sorted(reasons.items())])
        write_json(args.output / "summary.json", summary)
        print(f"COMPLETE {scenes}/30 {scene['scene']} {summary['totals']}", flush=True)


if __name__ == "__main__":
    main()
