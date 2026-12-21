"""Freeze six scenarios using geometry alone."""
from pathlib import Path
import numpy as np
from scripts.spatial4R_equal import arm,task,write_json,read,METHODS
arm.select_robot("equal")
out=Path(__file__).parent/"protocol.json"
specs=[]
for i,yaw in enumerate((-.88,.54,1.18,-1.12,.86,-.42)):
    rng=np.random.default_rng(370100+i)
    for attempt in range(120):
        seeds=task(0)[0]+np.linspace(*rng.uniform(-.21,.21,(2,4)),13)
        seeds[:,0]+=yaw
        if i==5:
            seeds[:,1:]*=[1,-1,-1]
        goal=arm.position(seeds[-1])
        branch=arm.trace_ssm(seeds[-1],goal)
        if branch is None or np.max(abs(branch))>3.08: continue
        if not .75<np.linalg.norm(seeds[-1]-seeds[0])<1.55: continue
        if i<3:
            obs=arm.midpoint_obstacles(seeds[0],reference=seeds[-1])
            obs[0]["center"][2]+=[-.045,0,.045][i]
            if not arm.validate_path(seeds,obs,link_radius=.065)[0]: continue
        else:
            axis=[1,2,3][i-3]
            order=np.argsort(branch[:,axis])
            if i!=4: order=order[::-1]
            obs=None
            for q in branch[order[::12]]:
                for link in (5,3,7):
                    center=np.mean(arm.kinematics(q)[3][link],axis=0)
                    trial=[dict(type="sphere",center=center.tolist(),radius=.085)]
                    if arm.validate_path(seeds,trial,link_radius=.065)[0]:
                        obs=trial
                        break
                if obs: break
            if not obs: continue
        assert arm.validate_path(seeds,obs)[0]
        specs.append(dict(index=i,attempt=attempt,seeds=seeds.tolist(),goal=goal.tolist(),obstacles=obs,
                          family="midpoint" if i<3 else "goal obstruction"))
        print(i,attempt,goal,flush=True)
        break
    else: raise ValueError(i)
protocol=dict(dh=arm.PARAMETERS,robot="equal",tasks=specs,methods=list(METHODS),epsilon=.01,lock_probabilities=[.25]*4,
              pairs=["00","01","10","11"],budget=[100,150],length_check=[1000,1500],fallback=False,
              cover="base + up to two safe-goal additions + one screened bridge or goal attempt",
              selection="minimum native cost per method",failure_test="j/11, j=1..10, all joints")
if out.exists(): assert read(out)==protocol
else: write_json(out,protocol)
