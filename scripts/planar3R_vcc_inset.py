"""Create a separate experimental cover with a common inward face offset.

Never modify the frozen input or use audit witnesses to select individual cuts.
An offset is a heuristic. Re-audit every new checkpoint independently.
"""
import argparse
import hashlib
import json
from pathlib import Path
import time

import numpy as np

from scripts.planar3R_iris_regions import (
    ReliablePolytope, interior_point, load_iris_checkpoint, save_iris_checkpoint,
)
from scripts.planar3R_obstacle_benchmark import write_json


def inset_region(p, margin):
    if not np.isfinite(margin) or margin <= 0:
        raise ValueError("Expected a positive finite margin in radians")
    norms = np.linalg.norm(p.A, axis=1)
    if np.any(norms == 0):
        raise ValueError("Degenerate face")
    unit = p.A / norms[:, None]
    chart = ((np.abs(unit) > 1e-10).sum(axis=1) == 1) & (np.abs(p.b/norms-np.pi) < 1e-9)
    b = p.b - margin*norms*(~chart)
    if interior_point(p.A,b) is None:
        return None
    return ReliablePolytope(p.A.copy(), b)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--margin",type=float,required=True)
    args = parser.parse_args()
    settings = json.loads((args.source/"settings.json").read_text())
    files = sorted((args.source/"np2").glob("*.npz"))
    if not files or [p.name for p in files] != sorted(p.name for p in (args.source/"zo").glob("*.npz")):
        parser.error("Both backends must have matching scene lists")
    args.output.mkdir(parents=True,exist_ok=False)
    write_json(args.output/"settings.json",dict(source=settings, inset_radians=args.margin))
    for backend in ("np2","zo"):
        folder = args.output/backend
        folder.mkdir()
        for f in files:
            path = args.source/backend/f.name
            regions,meta = load_iris_checkpoint(path)
            if meta["backend"] != backend or meta["settings"] != settings or meta["scene"] != f.stem:
                raise ValueError(f"Unexpected checkpoint metadata in {path}")
            start = time.perf_counter()
            kept = [q for p in regions if (q := inset_region(p,args.margin)) is not None]
            if not kept:
                raise ValueError(f"No regions left for {path}")
            meta.update(inset_radians=args.margin, inset_seconds=time.perf_counter()-start,
                        original_faces=meta["faces"], faces=[len(p.b) for p in kept],
                        source_sha256=hashlib.sha256(path.read_bytes()).hexdigest())
            save_iris_checkpoint(folder/f.name,kept,meta)
            load_iris_checkpoint(folder/f.name)


if __name__ == "__main__":
    main()
