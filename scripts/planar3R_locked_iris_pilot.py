"""Pilot fresh locked-space IRIS on fixed paired 3R failures."""
import json
from pathlib import Path

from scripts.planar3R_obstacle_benchmark import write_json
from scripts.planar3R_post_failure_planner import plan_after_failure


def main():
    source = Path("results/planar3r/obstacle_benchmark_gap1e4_lock10")
    audit = Path("results/planar3r/recovery_coverage_audit")
    out = Path("results/planar3r/locked_iris_pilot")
    out.mkdir(exist_ok=True)
    cases = []
    for scene in ("circle_direct_01", "rectangle_passage_02", "rectangle_passage_05"):
        archived = json.loads((source / f"{scene}.json").read_text())
        witnesses = json.loads((audit / f"{scene}.json").read_text())["cases"]
        chosen = next((case for case in witnesses if case["witness"]), None)
        if chosen is None:
            continue
        for method, row in archived["methods"].items():
            trial = next(t for t in row["recovery"] if t["failed_joint"] == chosen["failed_joint"]
                         and t["progress_fraction"] == chosen["progress_fraction"])
            result = plan_after_failure(trial["failure_configuration"], trial["failed_joint"],
                                        trial["goal_point"], trial["iris_checkpoint"],
                                        region_source="fresh_iris")
            result.update(scene=scene, prior_method=method, prior_status=trial["status"],
                          progress_fraction=trial["progress_fraction"])
            cases.append(result)
            write_json(out / "pilot.json", cases)
            print(scene, method, trial["status"], result["status"], flush=True)


if __name__ == "__main__":
    main()
