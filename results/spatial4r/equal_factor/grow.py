"""Design one bridge per task without reading online trials, then replay frozen paths."""
from pathlib import Path
import sys
from time import perf_counter
from pydrake.common import RandomGenerator
import numpy as np
from scripts.spatial4R_expand import (arm, inputs, write_json, digest, scene_metadata,
    generate_regions, shrink, save_iris_checkpoint, VPolytope, validate, covered, seed, overlaps)
from scripts.spatial4R_pilot import masks
from scripts.spatial4R_pilot_checks import coverage
from scripts.spatial4R_pilot_replay import replay
from scripts.spatial4R_arc import read

def choose(ps, branches, obs, goals, hit, index):
    reach=masks(ps,branches,obs)[2]
    rng=RandomGenerator(64001+index)
    candidates=[]
    for p in ps:
        poly=p.to_drake()
        for _ in range(32):
            u=poly.UniformSample(rng,poly.ChebyshevCenter(),mixing_steps=40)
            for j in range(4):
                for g in goals[hit][::4]:
                    q=u.copy()
                    q[j]=g[j]
                    if not p.contains(q):
                        continue
                    if any(r.contains(q) and any(a-1e-8<=q[j]<=b+1e-8 for a,b in reach[j][k])
                           for k,r in enumerate(ps)):
                        continue
                    x=(q+g)/2
                    if arm.collision_free(x,obs,arm.LINK_RADIUS+.04):
                        candidates.append((np.max(abs(g-q)),x,j,q,g))
    if candidates:
        dist,x,j,q,g=min(candidates,key=lambda c:c[0])
        return x,dict(kind="bridge",joint=j+1,start=q.tolist(),goal=g.tolist(),count=len(candidates))
    if not hit.all():
        return seed(goals,hit),dict(kind="goal")
    return None,dict(kind="unchanged")

arm.select_robot("equal")
root=Path(__file__).parent
i=int(sys.argv[1])
src=root.parent/"equal_02"/str(i)
dst=root/"expanded"/str(i)
dst.mkdir(exist_ok=True,parents=True)
cfg,base,ps,obs,start,goal=inputs(src)
t=perf_counter()
branches,_=arm.compute_ssms(goal,reference=cfg["reference"])
goals=np.vstack([q for b in branches for q in b[:-1] if arm.collision_free(q,obs)])
hit=covered(ps,goals)
assert int(hit.sum())==cfg["final_hits"]
x,design=choose(ps,branches,obs,goals,hit,i)
if "goal" in sys.argv[2:]:
    assert not hit.all()
    x,design=seed(goals,hit),dict(kind="goal",rejected_bridge=design)
print(design,flush=True)
if x is not None:
    if "verify_bridge" in sys.argv[2:]:
        from scripts.spatial4R_pilot import load_iris_checkpoint
        regions,meta=load_iris_checkpoint(dst/"raw.npz",expected_dimension=4)
        assert meta["model"]==scene_metadata(obs) and design["kind"]=="bridge"
        design.update(reused_raw=True,original_generation_s=meta["generation_seconds"])
    else:
        regions,meta=generate_regions(dst/("goal_raw.npz" if "goal" in sys.argv[2:] else "raw.npz"),obs,max_regions=1,seeds=[x],coverage_radius=.9)
    p=shrink(regions[0],.04,start)
    assert p is not None and (p.contains(x) or design.get("reused_raw")) and any(list(overlaps([a,p])) for a in ps)
    extra=dst/"screen.npz"
    save_iris_checkpoint(extra,[p],dict(meta,inset=.04))
    v=VPolytope(p.to_drake()).vertices().T
    check=validate(str(extra),5000,87001+i)
    assert not check["collisions"] and all(arm.collision_free(a,obs) for a in v)
    ps.append(p)
    design.update(seed_retained=bool(p.contains(x)),seed=x.tolist(),vertices=len(v),tested=check["sampled_configurations"])
    if design["kind"]=="bridge":
        q=np.array(design["start"])
        j=design["joint"]-1
        reach=masks(ps,branches,obs)[2]
        design["bridged"]=any(r.contains(q) and any(a-1e-8<=q[j]<=b+1e-8 for a,b in reach[j][k])
                               for k,r in enumerate(ps))
    if design.get("reused_raw"):
        assert design["bridged"]
path=dst/"expanded.npz"
save_iris_checkpoint(path,ps,dict(model=scene_metadata(obs),source=digest(base),design=design))
cfg.update(source_sha256=digest(base),design=design,cover=path.name,sha256=digest(path),
           regions=len(ps),prior_hits=int(hit.sum()),final_hits=int(covered(ps,goals).sum()))
write_json(dst/"cover.json",cfg)
coverage(dst)
cfg["additional_s"]=perf_counter()-t
write_json(dst/"cover.json",cfg)
print(design,cfg["final_hits"],flush=True)
for label,old in [("low",src),("high",root/"original_high"/str(i))]:
    if not (old/"nominal.json").exists():
        continue
    data=read(old/"nominal.json")
    assert data["cover_sha256"]==cfg["source_sha256"]
    data["original_cover_sha256"]=data["cover_sha256"]
    data["cover_sha256"]=cfg["sha256"]
    data["fixed_path_source"]=digest(old/"nominal.json")
    write_json(dst/"nominal.json",data)
    replay(dst,"online")
    for f in ["online","nominal"]:
        (dst/(f+".json")).rename(dst/(f+"_fixed_"+label+".json"))
