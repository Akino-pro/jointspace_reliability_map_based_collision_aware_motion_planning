"""Audit positive map predictions with no grid witness, keeping the original labels."""
from pathlib import Path
from unittest.mock import patch
from scripts.planar3R_formal import read, write_json, LinearGCS, fast_nominal, load_iris_checkpoint
from scripts.planar3R_post_failure_planner import plan_after_failure
from scripts.planar3R_recovery_bridge_replay import validate

out = Path(__file__).parent
checks = []
for scene in read(out/"protocol.json")["scenes"]:
    folder = out/scene["scene"]
    for r in read(folder/"independent.json")["rows"]:
        if not r["connected"] or r["grid"]:
            continue
        checkpoint = folder/"base.npz"
        with patch.object(LinearGCS,"solveGCS",fast_nominal):
            t = plan_after_failure(r["q"],r["joint"],scene["goal"],checkpoint_path=checkpoint,optimize_slice=True)
        validate(t,load_iris_checkpoint(checkpoint)[1]["model"])
        print(scene["scene"],r["joint"],t["status"])
        checks.append(dict(source=r,replay=t))
write_json(out/"grid_miss_replay.json",checks)
