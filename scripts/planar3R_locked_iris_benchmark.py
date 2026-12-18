"""Replay all frozen recovery trials using freshly inflated locked-space regions."""
import argparse
import json
from pathlib import Path
from unittest.mock import patch

from gcs.linear import LinearGCS
from scripts.planar3R_obstacle_benchmark import write_json
from scripts.planar3R_obstacle_rerun import GAP, solve_with_shared_tolerance
from scripts.planar3R_post_failure_planner import plan_after_failure


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    files = sorted(args.source.glob("*.json"))
    write_json(args.output / "protocol.json", dict(
        source=str(args.source), recovery_region_source="fresh_iris", solver_gap=GAP,
        seed_budget=36, region_budget=24, configuration_margin=.005,
        recovery_trials_per_method_scene=30,
    ))
    completed = 0
    with patch.object(LinearGCS, "solveGCS", solve_with_shared_tolerance):
        for file in files:
            source = json.loads(file.read_text())
            if not source.get("complete"):
                continue
            path = args.output / file.name
            if path.exists():
                scene = json.loads(path.read_text())
            else:
                scene = {key: val for key, val in source.items() if key not in ("methods", "complete")}
                scene["methods"] = {key: dict(val, recovery=[]) for key, val in source["methods"].items()}
                scene["complete"] = False
            for method, original in source["methods"].items():
                trials = scene["methods"][method]["recovery"]
                done = {(trial["failed_joint"], trial["progress_fraction"]) for trial in trials}
                for trial in original["recovery"]:
                    if (trial["failed_joint"], trial["progress_fraction"]) in done:
                        continue
                    result = plan_after_failure(
                        trial["failure_configuration"], trial["failed_joint"],
                        trial["goal_point"], trial["iris_checkpoint"], region_source="fresh_iris",
                    )
                    result.update(progress_fraction=trial["progress_fraction"],
                                  prior_status=trial["status"])
                    trials.append(result)
                    write_json(path, scene)
                print(f"RECOVERY {scene['scene']} {method} "
                      f"{sum(item['success'] for item in trials)}/{len(trials)}", flush=True)
            scene["complete"] = True
            write_json(path, scene)
            completed += 1
            print(f"COMPLETE {completed}/30 {scene['scene']}", flush=True)


if __name__ == "__main__":
    main()
