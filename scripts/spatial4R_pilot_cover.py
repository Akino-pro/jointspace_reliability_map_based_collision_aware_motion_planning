"""Small spatial IRIS-NP pilot with independent checks before nominal solves."""
import sys, json
from pathlib import Path
from time import perf_counter
import numpy as np
from pydrake.geometry.optimization import VPolytope
from scripts import spatial4R_model as model
from scripts.spatial4R_iris import generate_regions
from scripts.spatial4R_validate_iris import validate
from scripts.planar3R_holdout import shrink, write_json, digest, save_iris_checkpoint


def task(index):
    seeds = np.array(json.loads(Path("data/seeds/spatial4R_ftwmax_midpoint_iris_seeds.json").read_text())["waypoints"])
    if index in (1,2,4,5,6,7):
        rng = np.random.default_rng(49000+index)
        seeds += np.linspace(*rng.uniform(-.045,.045,(2,4)),len(seeds))
    obstacles = model.midpoint_obstacles(seeds[0],reference=seeds[-1])
    if index in (4,5):
        obstacles[0]["center"][2] += .03 if index==4 else -.03
    elif index in (6,7):
        obstacles = [dict(type="sphere",center=[.77433,.93831,-.73802+(.025 if index==6 else -.025)],radius=.085)]
    elif index==3:
        # Diagnostic only. Place a sphere near the third joint's SSM maximum.
        obstacles = [dict(type="sphere",center=[.77433,.93831,-.73802],radius=.085)]
    else:
        obstacles[0]["center"][2] += [0,.055,-.055][index]
    return seeds,obstacles


def prepare(out,index,scene=None):
    out.mkdir(parents=True,exist_ok=True)
    seeds,obs = task(index) if scene is None else scene
    if (out/"raw.npz").exists():
        raise ValueError("Use a fresh folder for generation")
    t = perf_counter()
    ps,meta = generate_regions(out/"raw.npz",obs,seeds=seeds,coverage_radius=.9)
    gen = perf_counter()-t
    data = dict(index=index,start=seeds[0].tolist(),reference=seeds[-1].tolist(),
                goal=model.position(seeds[-1]).tolist(),obstacles=obs,iris_seconds=gen,
                regions=len(ps),radius=.9,checks=[])
    if scene is not None:
        data.update(robot=model.ROBOT_PARAMETER_SET,seeds=seeds.tolist())
    for margin in (.04,.08,.12):
        t = perf_counter()
        regions = [q for p in ps if (q:=shrink(p,margin,seeds[0])) is not None]
        if not regions:
            break
        path = out/f"inset_{int(margin*100):02}.npz"
        save_iris_checkpoint(path,regions,dict(meta,inset=margin))
        vertices = np.vstack([VPolytope(p.to_drake()).vertices().T for p in regions])
        bad = sum(not model.collision_free(q,obs) for q in vertices)
        r = validate(str(path),5000,54000+100*index+int(margin*100))
        r.update(vertices=len(vertices),vertex_bad=bad,margin=margin,seconds=perf_counter()-t,
                 start_covered=any(p.contains(seeds[0]) for p in regions),
                 reference_covered=any(p.contains(seeds[-1]) for p in regions))
        print(r,flush=True)
        data["checks"].append(r)
        if not (bad or r["collisions"]) and r["start_covered"]:
            data.update(cover=path.name,sha256=digest(path))
            break
    write_json(out/"cover.json",data)
    if "cover" not in data:
        raise ValueError("Cover rejected")


if __name__=="__main__":
    prepare(Path(sys.argv[1]),int(sys.argv[2]))
