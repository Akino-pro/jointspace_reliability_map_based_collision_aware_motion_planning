"""Check for a direct same-parent recovery at each mismatch using nearby trace seeds."""
import json
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
from scripts import spatial7R_model as arm
from scripts.planar3R_iris_regions import load_iris_checkpoint

arm.select_robot('equal')
root=Path(__file__).resolve().parent
out=[]
for case in json.loads((root/'diagnostic.json').read_text()):
    p=root/str(case['scene'])
    cfg=json.loads((p/'protocol.json').read_text())
    row=next(r for r in json.loads((p/'recovery.json').read_text())['rows']
             if all(r[k]==case[k] for k in ['index','joint','method']))
    q=np.array(row['q'])
    j=row['joint']-1
    goal=np.array(cfg['goal'])
    obs=cfg['obstacles']
    parents,_=load_iris_checkpoint(p/'raw.npz',expected_dimension=7)
    bs,_=arm.compute_ssms(goal,reference=np.array(cfg['reference']),attempts=32)
    active=np.arange(7)!=j
    def full(z):
        x=q.copy()
        x[active]=z
        return x
    record=dict(scene=case['scene'],index=row['index'],joint=j+1,method=row['method'],q=q.tolist(),witness=None,roots=[])
    for b in bs:
        x=np.asarray(b)
        offset=x[:,j]-q[j]
        for k in np.where(offset[:-1]*offset[1:]<=0)[0]:
            fit=least_squares(lambda z:arm.pose_residual(full(z),goal),x[k,active],
                              xtol=1e-14,gtol=1e-14,ftol=1e-14)
            y=full(fit.x)
            err=np.linalg.norm(fit.fun)
            if err>1e-8:continue
            record['roots'].append(dict(y=y.tolist(),error=float(err),
                max_violation=[float(np.max(a.A@y-a.b)) for a in parents],
                collision_free=bool(arm.collision_free(y,obs))))
            for i,parent in enumerate(parents):
                if parent.contains(q) and parent.contains(y) and arm.validate_path([q,y],obs,spacing=.001)[0]:
                    record.update(witness=y.tolist(),parent=i,error=float(err),length=float(np.linalg.norm(y-q)))
                    break
            if record['witness']:break
        if record['witness']:break
    out.append(record)
    print(row['index'],record.get('error'),record.get('length'))
(root/'witness.json').write_text(json.dumps(out,indent=2)+'\n')
