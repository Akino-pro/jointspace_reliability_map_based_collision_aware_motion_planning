"""Compare paired checkpoint and online metrics for the same named scenes."""
import csv
import json
from pathlib import Path

here = Path(__file__).parent
rows = []
for pilot in ("08","10"):
    folder = here.parent/f"vcc_pilot_{pilot}"
    offline = {(r["scene"],r["backend"]):r for r in csv.DictReader((folder/"audit/metrics.csv").open())}
    for r in csv.DictReader((folder/"comparison.csv").open()):
        if r["cover"] == "np":
            continue
        metrics = offline[r["scene"],r["cover"]]
        assert metrics["screen_pass"] == "True"
        assert int(metrics["edges"]) == int(r["edges"])
        summary = dict(pilot=pilot, scene=r["scene"], backend=r["cover"], method=r["method"],
                       regions=metrics["regions"], reachable_goals=metrics["reachable_goals"],
                       frozen_connected=metrics["connected_locks"], eligible=metrics["eligible_locks"],
                       edges=r["edges"], nominal_length=r["length"], slice=r["pure"], total=r["total"],
                       trials=r["trials"], solve_seconds=float(r["stage1"])+float(r["stage2"]))
        rows.append(summary)
with (here/"bridge_comparison.csv").open("w",newline="") as f:
    w = csv.DictWriter(f,fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
for backend in ("np2","zo"):
    for scene in ("circle_direct_01","rectangle_passage_01"):
        before,after=[json.loads((here.parent/f"vcc_pilot_{version}"/"audit"/f"{scene}_{backend}.json").read_text()) for version in ("08","10")]
        assert len(before["locks"]) == len(after["locks"])
        for old,new in zip(before["locks"],after["locks"]):
            assert all(old[key]==new[key] for key in ("joint","method","fraction"))
            assert not old["connected"] or new["connected"]
        gains = [new["joint"] for old,new in zip(before["locks"],after["locks"]) if not old["connected"] and new["connected"]]
        print(backend,scene,"newly connected joint IDs",gains)
