"""Equal-link 4R pilot. Freeze geometric tasks before running the four objectives."""
from pathlib import Path
import sys
import numpy as np
from scripts.spatial4R_pilot import arm,inputs,write_json,digest,solve,METHODS
from scripts.spatial4R_pilot_cover import prepare,task
from scripts.spatial4R_expand import expand
from scripts.spatial4R_pilot_checks import coverage
from scripts.spatial4R_pilot_replay import replay
from scripts.spatial4R_arc import read


def scene(i):
    # Only reuse angular seed templates, recompute all Cartesian geometry.
    seeds,_ = task([0,1,4,5][i])
    obs = arm.midpoint_obstacles(seeds[0],reference=seeds[-1])
    if i==1:
        obs[0]["center"][2]+=.055
    if i>=2:
        goal = arm.position(seeds[-1])
        branch = arm.trace_ssm(seeds[-1],goal)
        if branch is None:
            raise ValueError("No closed goal branch")
        for axis in ([2,1,3,0] if i==2 else [1,3,0,2]):
            q = branch[np.argmax(branch[:,axis]) if i==2 else np.argmin(branch[:,axis])]
            for link in (5,3,7):
                c = np.mean(arm.kinematics(q)[3][link],axis=0)
                obs = [dict(type="sphere",center=c.tolist(),radius=.085)]
                if arm.validate_path(seeds,obs,link_radius=.06)[0]:
                    return seeds,obs
        raise ValueError("No safe corridor for obstruction")
    return seeds,obs


def freeze(out):
    tasks = []
    for i in range(4):
        seeds,obs = scene(i)
        assert arm.validate_path(seeds,obs)[0]
        tasks.append(dict(index=i,seeds=seeds.tolist(),obstacles=obs))
    cfg = dict(robot=arm.ROBOT_PARAMETER_SET,dh=arm.PARAMETERS,tasks=tasks,methods=list(METHODS),
               objective="existing M4",epsilon=.01,lock_probabilities=[.25]*4,fallback=False)
    path=out/"protocol.json"
    if path.exists() and read(path)!=cfg:
        raise ValueError("Changed protocol")
    write_json(path,cfg)


def run(out,phase,i):
    cfg = read(out/"protocol.json")
    assert cfg["dh"]==arm.PARAMETERS and cfg["robot"]==arm.ROBOT_PARAMETER_SET
    spec = cfg["tasks"][i]
    folder = out/str(i)
    if phase=="base":
        prepare(out/"base"/str(i),i,(np.array(spec["seeds"]),spec["obstacles"]))
    elif phase=="grow":
        expand(folder,i,out/"base")
        coverage(folder)
    else:
        info,_,_,_,_,_ = inputs(folder)
        assert info["seeds"]==spec["seeds"] and info["obstacles"]==spec["obstacles"]
        assert not any(v["bad"] for v in read(folder/"coverage.json").values())
        if phase=="solve":
            solve(folder)
        elif phase=="connected_check":
            solve(folder,methods=("connected",),budget=(1000,1500),filename="connected_check.json")
        elif phase=="length_check":
            solve(folder,methods=("length",),budget=(1000,1500),filename="length_check.json")
        elif phase in ("audit","online"):
            replay(folder,phase)
        else:
            raise ValueError(phase)


if __name__=="__main__":
    arm.select_robot("equal")
    out = Path(sys.argv[1])
    out.mkdir(parents=True,exist_ok=True)
    if sys.argv[2]=="freeze":
        freeze(out)
    else:
        run(out,sys.argv[2],int(sys.argv[3]))
