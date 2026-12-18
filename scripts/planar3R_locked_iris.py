"""Regenerate 3R recovery regions directly in locked coordinates."""
import itertools
import time

import numpy as np

from scripts.planar3R_collision import is_collision_free
from scripts.planar3R_drake_iris import build_drake_plant
from scripts.planar3R_post_failure_planner import LockedSlice


def generate_locked_regions(start, safe_goals, failed_joint, angle, model):
    from pydrake.geometry.optimization import IrisOptions
    try:
        from pydrake.geometry.optimization import IrisInConfigurationSpace as inflate
    except ImportError:
        from pydrake.geometry.optimization import IrisNp as inflate

    began = time.perf_counter()
    locked = failed_joint - 1
    active = [i for i in range(3) if i != locked]
    obstacles = model["obstacles"]
    radius = float(model["link_radius"])
    lengths = model["link_lengths"]
    diagram, plant, _, urdf = build_drake_plant(lengths, obstacles, radius, (failed_joint, angle))
    regions, failures = [], []
    try:
        context = diagram.CreateDefaultContext()
        plant_context = plant.GetMyMutableContextFromRoot(context)
        options = IrisOptions()
        options.require_sample_point_is_contained = True
        options.iteration_limit = 5
        options.termination_threshold = -1
        options.relative_termination_threshold = 0.02
        options.num_collision_infeasible_samples = 100
        options.configuration_space_margin = .005
        options.random_seed = 0
        seeds = [start[active], *(goal[active] for goal in safe_goals)]
        for goal in safe_goals:
            seeds.extend((1 - t) * start[active] + t * goal[active]
                         for t in np.linspace(.1, .9, 9))
        lattice = np.asarray(list(itertools.product(np.linspace(-2.9, 2.9, 11), repeat=2)))
        distance = np.linalg.norm(lattice - start[active], axis=1)
        distance += np.min([np.linalg.norm(lattice - goal[active], axis=1)
                            for goal in safe_goals], axis=0)
        seeds.extend(lattice[np.argsort(distance, kind="stable")])
        attempted = 0
        for seed in seeds:
            if attempted >= 36 or len(regions) >= 24:
                break
            if any(region.contains(seed, tol=-1e-6) for region in regions):
                continue
            full = start.copy()
            full[active] = seed
            if not is_collision_free(full, obstacles, lengths, radius):
                continue
            attempted += 1
            plant.SetPositions(plant_context, seed)
            try:
                region = inflate(plant, plant_context, options)
            except RuntimeError as exc:
                failures.append(str(exc))
                continue
            regions.append(LockedSlice(region.A(), region.b()))
    finally:
        urdf.unlink(missing_ok=True)
    return regions, dict(generation_seconds=time.perf_counter() - began,
                         attempted_seeds=attempted, generated_regions=len(regions),
                         seed_failures=failures, collision_samples=100,
                         configuration_margin=.005)
