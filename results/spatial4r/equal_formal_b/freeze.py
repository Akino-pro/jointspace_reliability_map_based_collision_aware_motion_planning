"""Freeze replacement scenarios and ordered reserves using geometry alone."""
from pathlib import Path
import numpy as np
from scripts.spatial4R_equal import arm,task,write_json,read,METHODS
arm.select_robot("equal")
out=Path(__file__).parent/"protocol.json"
prior=read(out.parent.parent/"equal_formal"/"protocol.json")
specs=prior["tasks"].copy()
assert len(specs)==60
for i in range(60,180):
    rng=np.random.default_rng(925100+i)
    yaw=rng.uniform(-1.35,1.35)
    for attempt in range(120):
        seeds=task(0)[0]+np.linspace(*rng.uniform(-.21,.21,(2,4)),13)
        seeds[:,0]+=yaw
        if i%4 in (1,2):
            seeds[:,1:]*=[1,-1,-1]
        goal=arm.position(seeds[-1])
        branch=arm.trace_ssm(seeds[-1],goal)
        if branch is None or np.max(abs(branch))>3.08: continue
        if not .75<np.linalg.norm(seeds[-1]-seeds[0])<1.55: continue
        axis=[2,1,3,1,2,3,2,1,3,2][i%10]
        order=np.argsort(branch[:,axis])
        if i%2==0: order=order[::-1]
        obs=None
        for q in branch[order[::12]]:
            for link in ((5,7,3),(7,3,5),(3,5,7))[i%3]:
                center=np.mean(arm.kinematics(q)[3][link],axis=0)
                trial=[dict(type="sphere",center=center.tolist(),radius=[.10,.09,.11,.085,.095,.085,.09,.1,.085,.09][i%10])]
                if arm.validate_path(seeds,trial,link_radius=.065)[0]:
                    obs=trial
                    break
            if obs: break
        if not obs: continue
        assert arm.validate_path(seeds,obs)[0]
        specs.append(dict(index=i,attempt=attempt,seeds=seeds.tolist(),goal=goal.tolist(),obstacles=obs,
                          family="goal obstruction"))
        print(i,attempt,goal,flush=True)
        break
    else: raise ValueError(i)
protocol=dict(dh=arm.PARAMETERS,robot="equal",tasks=specs,methods=list(METHODS),epsilon=.01,lock_probabilities=[.25]*4,
              pairs=["00","01","10","11"],budget=[100,150],length_check=[1000,1500],fallback=False,
              cover="base + up to two safe-goal additions + one screened bridge or goal attempt",
              eligibility="criteria.json",validate_rounded=True,selection="minimum native cost per method",failure_test="j/11, j=1..10, all joints")
assert dict(protocol,tasks=specs[:60])==prior
assert len({repr(t["seeds"]) for t in specs})==180
assert len({repr(t["obstacles"]) for t in specs})==180
if out.exists(): assert read(out)==protocol
else: write_json(out,protocol)
