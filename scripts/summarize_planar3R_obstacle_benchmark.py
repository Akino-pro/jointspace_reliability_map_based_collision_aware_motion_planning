"""Report progress and summarize paired results in a 3R benchmark directory."""
import argparse
import csv
import json
import math
from pathlib import Path
from statistics import mean


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    parser.add_argument("--write-csv", action="store_true")
    args = parser.parse_args()
    methods = ("reliability", "length_only")
    scenes = []
    for path in sorted(args.directory.glob("*.json")):
        value = json.loads(path.read_text(encoding="utf-8"))
        if isinstance(value, dict) and "methods" in value:
            scenes.append(value)
    complete = [scene for scene in scenes
                if (scene.get("complete", False) if "recovery_trials_planned" in scene
                    else all("recovery" in scene["methods"].get(name, {}) for name in methods))]
    paired_success = [scene for scene in complete
                      if all(scene["methods"][name]["success"] for name in methods)]
    outcomes = {key: 0 for key in ("both_success", "reliability_only", "length_only", "both_fail")}
    rows = []
    for scene in complete:
        a, b = (scene["methods"][name] for name in methods)
        outcomes[{(True, True): "both_success", (True, False): "reliability_only",
                  (False, True): "length_only", (False, False): "both_fail"}[
                      bool(a["success"]), bool(b["success"])]] += 1
        for name in methods:
            item = scene["methods"][name]
            rows.append(dict(scene=scene["scene"], seed=scene["seed"], shape=scene["shape"],
                             layout=scene["layout"], method=name, nominal_success=item["success"],
                             status=item.get("status"), length=item.get("path_length"),
                             mean_reliability=item.get("mean_path_reliability"),
                             seconds=item.get("total_seconds"),
                             recovery_scheduled=scene.get("recovery_trials_planned", 9),
                             recovery_attempts=len(item["recovery"]),
                             recovery_success=sum(trial["success"] for trial in item["recovery"])))
    print(f"Completed scenes: {len(complete)}; nominal records: "
          f"{sum(len(scene['methods']) for scene in scenes)}; paired outcomes: {outcomes}")
    for name in methods:
        items = [row for row in rows if row["method"] == name]
        success = sum(row["recovery_success"] for row in items)
        print(f"{name}: nominal {sum(row['nominal_success'] for row in items)}/{len(items)}, "
              f"recovery {success}/{sum(row['recovery_attempts'] for row in items)} attempted, "
              f"end-to-end {success}/{sum(row["recovery_scheduled"] for row in items)} scheduled")
        paired = [scene["methods"][name] for scene in paired_success]
        if paired:
            print(f"  jointly successful n={len(paired)}; "
                  f"mean length={mean(item['path_length'] for item in paired):.6f}; "
                  f"mean reliability={mean(item['mean_path_reliability'] for item in paired):.6f}; "
                  f"paired recovery={sum(t['success'] for item in paired for t in item['recovery'])}"
                  f"/{sum(scene.get("recovery_trials_planned", 9) for scene in paired_success)}")
    for name in methods:
        paired_trials = [trial for scene in paired_success
                         for trial in scene["methods"][name]["recovery"]
                         if "slice_success" in trial]
        if not paired_trials:
            continue
        online = sorted(trial["total_online_seconds"] for trial in paired_trials)
        fallback = [trial for trial in paired_trials if "fallback_seconds" in trial]
        print(f"{name}: slice-only {sum(t['slice_success'] for t in paired_trials)}/{len(paired_trials)}; "
              f"fallback rescued {sum(t['fallback_status'] == 'success' for t in fallback)}/{len(fallback)}; "
              f"timeouts {sum(t['fallback_status'] == 'time_budget_exceeded' for t in fallback)}; "
              f"online p95={online[math.ceil(.95 * len(online)) - 1]:.3f}s; max={online[-1]:.3f}s")
    if args.write_csv and rows:
        with (args.directory / "summary.csv").open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)


if __name__ == "__main__":
    main()
