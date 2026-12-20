"""Generate isolated offline VCC pilots. Run from the repository root with -m."""
import argparse
import hashlib
import importlib.metadata
import json
from pathlib import Path
import resource
import subprocess
import sys
import time

import numpy as np
from pydrake.common import Parallelism, RandomGenerator
from pydrake.planning import (IrisFromCliqueCoverOptions, IrisInConfigurationSpaceFromCliqueCover,
                              IrisNp2Options, IrisZoOptions)

from scripts.planar3R_iris_regions import ReliablePolytope, load_iris_checkpoint, save_iris_checkpoint
from scripts.planar3R_obstacle_benchmark import write_json
from scripts.planar3R_vcc_probe import make_checker

ROOT = Path("results/planar3r")
NP = ROOT / "obstacle_benchmark"
FROZEN = ROOT / "obstacle_benchmark_gap1e4_lock10"
PILOTS = ["circle_direct_01", "rectangle_passage_01"]


def covered(regions, points):
    mask = np.zeros(len(points), dtype=bool)
    for p in regions:
        mask |= np.all(points @ p.A.T <= p.b + 1e-8, axis=1)
    return mask


def generate(scene, backend, out, cfg):
    _, meta = load_iris_checkpoint(NP / f"{scene}.npz")
    model = meta["model"]
    d = json.loads((FROZEN / f"{scene}.json").read_text())
    if d["obstacles"] != model["obstacles"] or d["scene"] != scene or not d["complete"]:
        raise ValueError("Frozen scene mismatch")
    checker = make_checker(model)
    opts = IrisFromCliqueCoverOptions()
    opts.parallelism = Parallelism(1)
    opts.iteration_limit = 1
    opts.num_points_per_visibility_round = cfg["points"]
    # Use explicit outer rounds and a fixed free sample for observable stopping.
    opts.coverage_termination_threshold = 1.0
    inflation = {"np2": IrisNp2Options, "zo": IrisZoOptions}[backend]()
    common = inflation.sampled_iris_options
    common.parallelism = Parallelism(1)
    common.random_seed = cfg["seed"]
    common.epsilon = cfg["epsilon"]
    common.configuration_space_margin = cfg["margin"]
    common.max_iterations = cfg["iterations"]
    opts.iris_options = inflation
    rng = RandomGenerator(cfg["seed"])
    samples = np.random.default_rng(cfg["seed"]+1).uniform(-np.pi, np.pi, (4096, 3))
    free = samples[[checker.CheckConfigCollisionFree(q) for q in samples]]
    sets, rounds = [], []
    reason = "round_limit"
    start = time.perf_counter()
    for i in range(cfg["rounds"]):
        sets = IrisInConfigurationSpaceFromCliqueCover(checker, opts, rng, sets)
        regions = [ReliablePolytope(p.A().copy(), p.b().copy()) for p in sets[:cfg["budget"]]]
        fraction = float(covered(regions, free).mean())
        rounds.append(dict(round=i+1, returned=len(sets), retained=len(regions), coverage=fraction))
        print(rounds[-1], flush=True)
        if len(sets) >= cfg["budget"]:
            reason = "region_budget"
            break
        if fraction >= cfg["threshold"]:
            reason = "coverage_threshold"
            break
    if not regions:
        raise RuntimeError("No VCC regions generated")
    metadata = dict(scene=scene, backend=backend, model=model, settings=cfg, rounds=rounds,
                    stop_reason=reason, generation_seconds=time.perf_counter()-start,
                    generation_peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
                    faces=[len(p.b) for p in regions])
    save_iris_checkpoint(out, regions, metadata)
    load_iris_checkpoint(out)


def run_worker(command, log):
    with log.open("w") as stream:
        with subprocess.Popen(command, stdout=stream, stderr=subprocess.STDOUT) as proc:
            while proc.poll() is None:
                available = int(Path("/proc/meminfo").read_text().split("MemAvailable:")[1].split()[0])
                if available < 12*1024**2:
                    proc.kill()
                    raise MemoryError("12 GiB host reserve reached")
                time.sleep(.5)
    if proc.returncode:
        raise RuntimeError(f"Worker exited {proc.returncode}, see {log}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--scenes", nargs="+", default=PILOTS, help="Frozen scene names, or all")
    parser.add_argument("--backends", nargs="+", choices=["np2","zo"], default=["np2","zo"])
    for key, default in dict(seed=31000, points=70, rounds=8, budget=8, iterations=3,
                             threshold=.90, margin=.02, epsilon=.01).items():
        parser.add_argument("--"+key, type=type(default), default=default)
    parser.add_argument("--worker", nargs=2, help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.worker:
        scene, backend = args.worker
        cfg = json.loads((args.output/"settings.json").read_text())
        generate(scene, backend, args.output/backend/f"{scene}.npz", cfg)
        return
    if (min(args.rounds, args.budget, args.iterations) < 1 or args.points < 4
            or not 0 < args.threshold <= 1 or not 0 < args.margin < np.pi
            or not 0 < args.epsilon < 1 or not 0 <= args.seed < 2**31):
        parser.error("Invalid generation settings")
    known = sorted(p.stem for p in FROZEN.glob("*_??.json"))
    scenes = known if args.scenes == ["all"] else args.scenes
    if len(known)!=30 or set(scenes)-set(known):
        parser.error("Expected frozen scenes")
    cfg = {k:v for k,v in vars(args).items() if k not in ("worker","output","scenes","backends")}
    cfg.update(drake=importlib.metadata.version("drake"), threads=1, edge_step=.02,
               generator_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
    args.output.mkdir(exist_ok=True, parents=True)
    settings = args.output/"settings.json"
    if settings.exists() and json.loads(settings.read_text()) != cfg:
        parser.error("Settings changed. Choose a new output directory")
    write_json(settings,cfg)
    for scene in scenes:
        for backend in args.backends:
            folder = args.output/backend
            folder.mkdir(exist_ok=True)
            path = folder/f"{scene}.npz"
            log = path.with_suffix(".log")
            if path.exists():
                _, meta = load_iris_checkpoint(path)
                if (meta.get("settings"),meta.get("scene"),meta.get("backend")) != (cfg,scene,backend):
                    raise ValueError(f"Incompatible checkpoint {path}")
                continue
            print(scene, backend, flush=True)
            run_worker([sys.executable, "-B", "-u", "-m", "scripts.planar3R_vcc_batch",
                        "--output", str(args.output), "--worker", scene, backend], log)
            _, meta = load_iris_checkpoint(path)
            warnings = [s for s in log.read_text().splitlines() if "warn" in s.lower() or "fail" in s.lower()]
            write_json(path.with_suffix(".json"),dict(meta, warnings=warnings, bytes=path.stat().st_size))


if __name__ == "__main__":
    main()
