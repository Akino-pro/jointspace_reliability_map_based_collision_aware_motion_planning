"""Expand a frozen local 4R cover using safe goal samples only."""
from pathlib import Path
import sys
from time import perf_counter
import numpy as np
from pydrake.geometry.optimization import VPolytope
from scripts.spatial4R_pilot import arm,inputs,write_json,digest,scene_metadata,overlaps
from scripts.spatial4R_iris import generate_regions
from scripts.spatial4R_validate_iris import validate
from scripts.planar3R_holdout import save_iris_checkpoint,shrink

BASE = Path("results/spatial4r/np_pilot_01")


def covered(ps,q):
    return np.any([np.all(q@p.A.T<=p.b+1e-9,axis=1) for p in ps],axis=0)


def seed(points,hit):
    # Prefer uncovered samples near the covered set, maximizing new nearby goals.
    missing = points[~hit]
    d = np.max(np.abs(missing[:,None,:]-missing[None,:,:]),axis=2)
    gap = np.max(np.abs(missing[:,None,:]-points[hit][None,:,:]),axis=2).min(axis=1)
    score = (d<.72).sum(axis=1)/(1+10*np.maximum(gap-.56,0))
    return missing[np.argmax(score)]


def expand(folder,index,source=BASE):
    cfg,base,ps,obs,start,goal = inputs(source/str(index))
    folder.mkdir(exist_ok=True,parents=True)
    began = perf_counter()
    bs,_ = arm.compute_ssms(goal,reference=cfg["reference"])
    q = np.asarray([p for b in bs for p in b[:-1] if arm.collision_free(p,obs)])
    if not len(q):
        raise ValueError("No collision-free goal samples for expansion")
    hit = covered(ps,q)
    cfg.update(source_sha256=digest(base),goal_samples=len(q),initial_hits=int(hit.sum()),
               original_parents=len(ps),refine_faces=True,growth=[])
    for k in range(2):
        if hit.mean()>=.95:
            break
        # Start from the known safe reference when no goal sample is covered.
        x = seed(q,hit) if hit.any() else np.asarray(cfg["reference"])
        raw = folder/f"extra{k}.npz"
        if raw.exists():
            raise ValueError("Use fresh output folder")
        try:
            regions,meta = generate_regions(raw,obs,max_regions=1,seeds=[x],coverage_radius=.9)
        except RuntimeError as exc:
            if "within options.configuration_space_margin" not in str(exc):
                raise
            cfg["growth"].append(dict(seed=x.tolist(),accepted=False,reject="insufficient IRIS seed margin"))
            break
        entry = dict(seed=x.tolist(),generation_s=meta["generation_seconds"],accepted=False)
        cfg["growth"].append(entry)
        p = shrink(regions[0],.04,start)
        if p is None or not p.contains(x) or not any(list(overlaps([a,p])) for a in ps):
            entry["reject"]="empty, lost seed or isolated"
            break
        extra = folder/f"screen{k}.npz"
        save_iris_checkpoint(extra,[p],dict(meta,inset=.04))
        v = VPolytope(p.to_drake()).vertices().T
        test = validate(str(extra),5000,98400+10*index+k)
        entry.update(samples=test["sampled_configurations"],collisions=test["collisions"],
                     vertices=len(v),vertex_bad=sum(not arm.collision_free(a,obs) for a in v))
        if entry["collisions"] or entry["vertex_bad"]:
            entry["reject"]="unsafe"
            break
        ps.append(p)
        hit = covered(ps,q)
        entry.update(accepted=True,hits=int(hit.sum()))
        print(index,entry,flush=True)
    path = folder/"expanded.npz"
    save_iris_checkpoint(path,ps,dict(model=scene_metadata(obs),source=digest(base),growth=cfg["growth"]))
    cfg.update(cover=path.name,sha256=digest(path),regions=len(ps),final_hits=int(hit.sum()),
               expansion_s=perf_counter()-began)
    write_json(folder/"cover.json",cfg)


if __name__=="__main__":
    expand(Path(sys.argv[1]),int(sys.argv[2]),Path(sys.argv[3]) if len(sys.argv)>3 else BASE)
