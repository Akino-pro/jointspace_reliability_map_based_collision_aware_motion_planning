"""Repeat failed nominal solves in a separate directory with dual MOSEK form."""
import os,sys,json,runpy,shutil
from pathlib import Path
from unittest.mock import patch
import numpy as np
from scripts import spatial7R_two_stage_gcs_planner as gcs
from scripts import spatial7R_model as arm
from scripts.spatial4R_arc import interpolate
from scripts.spatial7R_post_failure_planner import plan_after_failure
root=Path(__file__).resolve().parent
base=root/sys.argv[1]
dest=root/'diagnostic'/base.name
dest.mkdir(parents=True,exist_ok=True)
shutil.copyfile(root/'design.json',dest.parent/'design.json')
for name in ['check.json','protocol.json','pruning.json','raw.npz']:
    shutil.copyfile(base/name,dest/name)
os.environ['EQUAL7R_OUTPUT']=str(dest)
original=gcs.compare_goal_sets
def dual(*args,**kwargs):
    args=list(args)
    for k in [6,7]:
        args[k]=dict(args[k],mosek_solve_form='dual')
    return original(*args,**kwargs)
with patch.object(gcs,'compare_goal_sets',dual):
    runpy.run_path(str(root.parent/'equal_independent/plan.py'),run_name='__main__')
def read(folder):
    return json.loads((folder/'nominal.json').read_text())
primary,new=read(base),read(dest)
assert primary['graph']==new['graph']
cfg=json.loads((base/'protocol.json').read_text())
goal=np.asarray(cfg['goal'])
for m,a in primary['methods'].items():
    if a['success']:continue
    b=new['methods'][m]
    assert a['graph_task_sha256']==b['graph_task_sha256'] and a['hull_targets_sha256']==b['hull_targets_sha256']
    assert b['solver_settings']['mosek_solve_form']=='dual'
    if not b['success']:continue
    rows=[]
    for k,q in enumerate(interpolate(np.array(b['waypoints']),np.arange(1,11)/11),1):
        for j in range(7):
            r=plan_after_failure(q,j+1,goal,checkpoint_path=dest/'raw.npz',max_paths=100,max_trials=150,ik_max_starts=24)
            if r['success']:
                x=np.array(r['waypoints'])
                assert r['graph_membership_valid'] and arm.validate_path(x,cfg['obstacles'],spacing=.001)[0]
                assert np.linalg.norm(x[0]-q)<1e-6 and np.max(abs(x[:,j]-q[j]))<1e-7
                assert np.linalg.norm(arm.pose_residual(x[-1],goal))<1e-6
            rows.append(dict(index=k,joint=j+1,q=q.tolist(),success=r['success'],status=r['status'],length=r.get('path_length'),waypoints=r.get('waypoints')))
    (dest/(m+'.json')).write_text(json.dumps(rows,allow_nan=False))
    print(m,len(rows),sum(r['success'] for r in rows))
