"""Four objectives with identical IRIS parents, cells, graph and target hulls."""
import argparse
import json
import os
import shutil
from pathlib import Path
from unittest.mock import patch

from scripts.planar3R_ablation_maps import METHODS
from scripts.planar3R_holdout import (LinearGCS, digest, run_scene, solve_with_shared_tolerance,
                                     write_json)


def prepare(source, out):
    cfg = json.loads((source/"protocol.json").read_text())
    cfg.update(methods=list(METHODS), common_graph=True, bridge="disabled",
               source_protocol=digest(source/"protocol.json"),
               controls="Joint refinement, shared faces and positive-volume parent overlaps",
               primary="All four nominal successes. Report nominal failures separately.")
    out.mkdir(parents=True,exist_ok=True)
    if (out/"protocol.json").exists():
        raise FileExistsError("Use run to resume an existing protocol")
    for s in cfg["scenes"]:
        src, dst = source/s["scene"], out/s["scene"]
        audit = json.loads((src/"audit.json").read_text())
        if not audit["passed"] or digest(src/"base.npz") != audit["files"]["base"]["sha256"]:
            raise ValueError("Invalid input")
        dst.mkdir(exist_ok=True)
        shutil.copyfile(src/"base.npz", dst/"base.npz")
        audit.update(files={"base":audit["files"]["base"]},bridge={"status":"disabled"},
                     source_audit=digest(src/"audit.json"))
        write_json(dst/"audit.json",audit)
    write_json(out/"protocol.json",cfg)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out",type=Path)
    parser.add_argument("phase",choices=["prepare","run"])
    parser.add_argument("--source",type=Path,default=Path("results/planar3r/heldout_3r_01_start"))
    parser.add_argument("--index",type=int)
    args = parser.parse_args()
    if args.phase=="prepare":
        prepare(args.source,args.out)
    else:
        cfg = json.loads((args.out/"protocol.json").read_text())
        if (os.environ.get("PLANAR3R_MOSEK_THREADS")!="2" or not cfg["common_graph"]
                or cfg["methods"]!=list(METHODS)):
            raise ValueError("Invalid ablation configuration")
        with patch.object(LinearGCS,"solveGCS",solve_with_shared_tolerance):
            for i,scene in enumerate(cfg["scenes"]):
                if args.index is None or i==args.index:
                    run_scene(args.out,scene,cfg)
