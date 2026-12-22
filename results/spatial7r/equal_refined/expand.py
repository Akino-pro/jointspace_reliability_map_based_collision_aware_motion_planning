"""Add at most two screened IRIS parents for recovery, without reading any planning outcome."""
from pathlib import Path
import json
from time import perf_counter
import numpy as np
from scripts import spatial7R_model as arm
from scripts.spatial7R_iris import generate_regions
from scripts.spatial7R_validate_iris import validate
from scripts.planar3R_iris_regions import load_iris_checkpoint, save_iris_checkpoint
from scripts.planar3R_ssm_interval_audit import overlaps
from scripts.planar3R_vcc_inset import inset_region
from scripts.planar3R_holdout import digest

arm.select_robot('equal')
root=Path(__file__).parent
src=root/'fine'
out=root/'expanded'
cfg=json.loads((out/'protocol.json').read_text())
assert cfg==json.loads((src/'protocol.json').read_text())
ps,meta=load_iris_checkpoint(src/'raw.npz',expected_dimension=7)
obs=cfg['obstacles']
assert meta['model']['dh']==arm.PARAMETERS and obs==meta['model']['obstacles']
goal=np.array(cfg['goal'])
t=perf_counter()
bs,_=arm.compute_ssms(goal,reference=cfg['reference'],attempts=32)
bs=[arm.trace_ssm(b[0],goal,step=cfg['map_step'],max_steps=16000) for b in bs]
safe=np.array([x for b in bs for x in b[:-1] if arm.collision_free(x,obs)])
def covered(parents):
    return np.logical_or.reduce([np.all(safe@p.A.T<=p.b+1e-9,axis=1) for p in parents])
hit=covered(ps)
report=dict(initial_hits=int(hit.sum()),safe=len(safe),source=digest(src/'raw.npz'),steps=[])
for k in range(2):
    # Thin the seed pool and score in a loop to avoid a dense sample-pair matrix.
    candidates=[]
    for q in safe[~hit][::16]:
        if not arm.collision_free(q,obs,link_radius=.12): continue
        gap=np.max(abs(safe[hit]-q),axis=1).min()
        if gap>.42:continue
        count=np.sum(np.max(abs(safe[~hit]-q),axis=1)<.53)
        candidates.append((int(count),q))
    if not candidates:break
    _,x=max(candidates,key=lambda c:c[0])
    log=dict(seed=x.tolist(),radius=.62,accepted=False)
    report['steps'].append(log)
    print('seed',k,log)
    raw=out/f'addition{k}.npz'
    if raw.exists():
        import ast
        assert k==0
        original=ast.literal_eval((out/'first_attempt.log').read_text().splitlines()[1].split('seed 0 ')[1])
        assert original['seed']==x.tolist() and original['radius']==.62
    try:
        regions,info=generate_regions(raw,obs,[x],coverage_radius=.62,max_regions=1)
    except RuntimeError as err:
        if 'configuration_space_margin' not in str(err):raise
        log['reject']=str(err)
        break
    log['iris_s']=info['generation_seconds']
    log['checks']=[]
    for margin in [.04,.02,.01]:
        p=inset_region(regions[0],margin)
        if p is None or not p.contains(x) or not any(list(overlaps([a,p])) for a in ps):continue
        path=out/f'candidate{k}.npz'
        save_iris_checkpoint(path,[p],info)
        result=validate(str(path),5000,81230+k)
        log['checks'].append([margin,result['collisions']])
        if result['collisions']:continue
        new=covered(ps+[p])
        if new.sum()<=hit.sum():continue
        ps.append(p)
        hit=new
        log.update(accepted=True,margin=margin,hits=int(hit.sum()))
        break
    print(log)
    if not log['accepted']:break
    (out/'growth.json').write_text(json.dumps(report,indent=2))
if len(ps)==2:raise RuntimeError('No additional validated parent')
report['expansion_s']=perf_counter()-t+report['steps'][0]['iris_s'] if (out/'first_attempt.log').exists() else perf_counter()-t
save_iris_checkpoint(out/'raw.npz',ps,dict(model=meta['model'],growth=report))
t=perf_counter()
check=validate(str(out/'raw.npz'),5000,91716)
check.update(validation_s=perf_counter()-t,expansion_s=report['expansion_s'],
             base_build_s=json.loads((src/'check.json').read_text())['build_s'])
(out/'check.json').write_text(json.dumps(check,indent=2))
(out/'growth.json').write_text(json.dumps(report,indent=2))
print(check)
assert check['collisions']==0
