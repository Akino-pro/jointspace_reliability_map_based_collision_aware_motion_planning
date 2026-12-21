"""Freeze replacement scenarios and ordered reserves using geometry alone."""
from pathlib import Path
import numpy as np
from scripts.spatial4R_equal import arm,task,write_json,read,METHODS
arm.select_robot("equal")
out=Path(__file__).parent/"protocol.json"
specs=[]
for i,yaw in enumerate((-.65,.34,1.04,-1.28,.73,.23,-.56,1.13,-.91,.49)):
    rng=np.random.default_rng(854700+i)
    for attempt in range(120):
        seeds=task(0)[0]+np.linspace(*rng.uniform(-.21,.21,(2,4)),13)
        seeds[:,0]+=yaw
        if i in (1,4):
            seeds[:,1:]*=[1,-1,-1]
        goal=arm.position(seeds[-1])
        branch=arm.trace_ssm(seeds[-1],goal)
        if branch is None or np.max(abs(branch))>3.08: continue
        if not .75<np.linalg.norm(seeds[-1]-seeds[0])<1.55: continue
        axis=[2,1,3,1,2,3,2,1,3,2][i]
        order=np.argsort(branch[:,axis])
        if i%2==0: order=order[::-1]
        obs=None
        for q in branch[order[::12]]:
            for link in (5,7,3):
                center=np.mean(arm.kinematics(q)[3][link],axis=0)
                trial=[dict(type="sphere",center=center.tolist(),radius=[.10,.09,.11,.085,.095,.085,.09,.1,.085,.09][i])]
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
              eligibility="reachable graph M2, M3, M4 weight vectors pairwise different above 1e-9",selection="minimum native cost per method",failure_test="j/11, j=1..10, all joints")
if out.exists() and len(read(out)["tasks"])==5:
    assert read(out)==dict(protocol,tasks=specs[:5])
    write_json(out,protocol)
elif out.exists(): assert read(out)==protocol
else: write_json(out,protocol)
