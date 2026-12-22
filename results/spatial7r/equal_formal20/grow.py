"""Sequential geometric intake, independent of planner or recovery outcomes."""
import json,shutil
from pathlib import Path
from time import perf_counter
import numpy as np
from scripts import spatial7R_model as arm
from scripts.spatial7R_iris import generate_regions
from scripts.spatial7R_validate_iris import validate
from scripts.planar3R_iris_regions import load_iris_checkpoint,save_iris_checkpoint
from scripts.planar3R_ssm_interval_audit import overlaps
from scripts.planar3R_vcc_inset import inset_region
from scripts.planar3R_holdout import digest

arm.select_robot('equal')
import os
out=Path(os.environ['EQUAL7R_OUTPUT']).resolve()
base=out.parent/'base'/out.name
root=out/'growth'
root.mkdir(exist_ok=True)
import fcntl
lock=(root/"active.lock").open("a")
fcntl.flock(lock,fcntl.LOCK_EX)
if (out/"check.json").exists():raise SystemExit(0)

cfg=json.loads((base/'protocol.json').read_text())
ps,meta=load_iris_checkpoint(base/'raw.npz',expected_dimension=7)
obs=cfg['obstacles']
assert meta['model']['dh']==arm.PARAMETERS and obs==meta['model']['obstacles']
goal=np.array(cfg['goal'])
bs,_=arm.compute_ssms(goal,reference=cfg['reference'],attempts=32)
bs=[arm.trace_ssm(b[0],goal,step=cfg['map_step'],max_steps=16000) for b in bs]
if any(b is None for b in bs):raise RuntimeError('A frozen SSM branch did not close')
safe=np.array([x for b in bs for x in b[:-1] if arm.collision_free(x,obs)])
def covered(p):
    return np.all(safe@p.A.T<=p.b+1e-9,axis=1)
hit=np.logical_or.reduce([covered(p) for p in ps])
initial_hits=int(hit.sum())
def save(p,v):
    tmp=p.with_suffix('.tmp')
    tmp.write_text(json.dumps(v,indent=2))
    tmp.replace(p)
def inflate(k,x,radius):
    raw=root/f'seed{k}.npz'
    log=dict(index=k,seed=x.tolist(),radius=radius,accepted=False,checks=[])
    print('Inflating',k,log,flush=True)
    if raw.exists():raw.rename(raw.with_suffix('.interrupted.npz'))
    try:
        rs,info=generate_regions(raw,obs,[x],coverage_radius=radius,max_regions=1)
    except RuntimeError as err:
        if 'configuration_space_margin' not in str(err):raise
        log['reject']=str(err)
        return log
    log['iris_s']=info['generation_seconds']
    for margin in (.04,.02,.01):
        p=inset_region(rs[0],margin)
        if p is None or not p.contains(x):continue
        if not any(list(overlaps([p,s])) for s in ps):continue
        new=covered(p)&~hit
        if not new.any():continue
        path=root/f'checked{k}.npz'
        save_iris_checkpoint(path,[p],info)
        ck=validate(str(path),5000,94000+100*int(out.name)+k)
        log['checks'].append([margin,ck['collisions']])
        if ck['collisions']:continue
        ps.append(p)
        hit[new]=True
        log.update(accepted=True,margin=margin,hits=int(hit.sum()),added=int(new.sum()))
        break
    return log
hist=root/'intake.json'
steps=json.loads(hist.read_text()) if hist.exists() else []
for r in steps:
    if r['accepted']:
        p=load_iris_checkpoint(root/('checked%d.npz'%r['index']),expected_dimension=7)[0][0]
        ps.append(p)
        hit|=covered(p)
        assert hit.sum()==r['hits']
for target in [30]:
    if (out/'check.json').exists():continue
    while 100*hit.mean()<target:
        t=perf_counter()
        if len(steps)>=18:raise RuntimeError('Review intake before adding seeds')
        failures=sum(not v['accepted'] for v in steps[-2:])
        radius=(.90,.74,.62)[failures]
        candidates=[]
        missing=safe[~hit]
        for q in missing[::20]:
            if not arm.collision_free(q,obs,link_radius=.135):continue
            if any(np.max(np.abs(q-r['seed']))<.10 for r in steps):continue
            gap=np.max(abs(safe[hit]-q),axis=1).min()
            if gap>radius*.77:continue
            count=np.sum(np.max(abs(missing-q),axis=1)<radius-.09)
            candidates.append((int(count),q))
        if not candidates:raise RuntimeError('No near uncovered seed')
        x=max(candidates,key=lambda entry:entry[0])[1]
        log=inflate(len(steps),x,radius)
        log.update(elapsed_s=perf_counter()-t,target=target)
        steps.append(log)
        save(hist,steps)
        print('Intake',log,flush=True)
    out.mkdir(exist_ok=True)
    for f in ['protocol.json','pruning.json']:shutil.copyfile(base/f,out/f)
    cfg['nominal_parents']=json.loads((base/'check.json').read_text())['regions']
    save(out/'protocol.json',cfg)
    save_iris_checkpoint(out/'raw.npz',ps,dict(model=meta['model'],source=digest(base/'raw.npz'),steps=steps))
    t=perf_counter()
    check=validate(str(out/'raw.npz'),5000,93000+int(out.name))
    check.update(validation_s=perf_counter()-t,expansion_s=sum(s['elapsed_s'] for s in steps),
                 hits=int(hit.sum()),safe=len(safe),target_pct=target,initial_hits=initial_hits)
    print('COVER',check,flush=True)
    if check['collisions']:raise RuntimeError('Expanded validation collision')
    save(out/'check.json',check)
