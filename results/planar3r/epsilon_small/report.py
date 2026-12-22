"""Compare native M4 solves with fixed-pool rescoring. No grid rescues."""
import csv
import hashlib
import json
import math
from pathlib import Path
from statistics import mean, median
import numpy as np

root=Path(__file__).resolve().parent
base=root.parent/'formal_d12_30'
def read(p):
    return json.loads(p.read_text())
def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def table(file,rows):
    if not rows:return
    with (root/file).open('w',newline='') as stream:
        w=csv.DictWriter(stream,fieldnames=list(rows[0]),lineterminator='\n')
        w.writeheader()
        w.writerows(rows)

cfg=read(root/'protocol.json')
old=read(base/'protocol.json')
assert all(cfg[k]==v for k,v in old.items() if k not in ['methods','fallback_seconds'])
eps={'connected':.01,**cfg['epsilon_sweep']}
assert list(eps.values())==[.01,.001,.0001,.00001,.000001]
keys={(j,k/11) for j in range(1,4) for k in range(1,11)}
def length(x):
    return math.fsum(math.dist(a,b) for a,b in zip(x,x[1:]))
def record(scene,k,m,info):
    assert m['reliability_epsilon']==eps[k] and m['reliability_rule']=='connected'
    assert m['geometry_cache_hit'] and m['mosek_threads']==2
    assert all(m[h]==info[h] for h in ['geometry_sha256','hull_targets_sha256'])
    for key in ['stage1_solver_settings','stage2_solver_settings']:
        settings=m[key]
        assert (settings['max_rounded_paths'],settings['max_rounding_trials'],settings['rounding_seed'])==(100,150,0)
    locks=m['recovery']
    successes={}
    unweighted=None
    if m['success']:
        assert m['cost_valid'] and m['graph_membership_valid'] and m['collision_free']
        assert abs(length(m['waypoints'])-m['path_length'])<1e-6
        unweighted=m['union_hull_baseline']['recomputed_cost']-eps[k]*m['path_length']
        assert unweighted>=-1e-6
        assert len(locks)==30 and {(t['failed_joint'],t['progress_fraction']) for t in locks}==keys
        for t in locks:
            if k!='connected':assert t['success']==t['slice_success'] and 'fallback_seconds' not in t
            if not t['slice_success']:continue
            x=t['waypoints']
            j=t['failed_joint']-1
            assert t['success'] and t.get('collision_free',True)
            assert abs(length(x)-t['path_length'])<1e-6
            assert max(abs(q[j]-t['locked_angle']) for q in x)<1e-6
            successes[j+1,t['progress_fraction']]=t['path_length']
    else:assert not locks
    gap=(m.get('quality') or {}).get('relative_gap')
    return dict(scene=scene,epsilon=eps[k],status=m['status'],planned=m['success'],
                nominal_rad=m.get('path_length'),integrated_risk=unweighted,
                cost=m.get('cost'),relative_gap=gap,query_s=m['total_seconds'],
                locks=len(locks),recovered=len(successes)),successes,[t['slice_seconds'] for t in locks]

detail=[]
pool=[]
matched={k:[] for k in eps}
response={k:[] for k in eps}
complete=[]
for scene in cfg['scenes']:
    name=scene['scene']
    folder=root/name
    if not (folder/'result.json').exists():continue
    current=read(folder/'result.json')
    if not current['complete']:continue
    ref=read(base/name/'result.json')
    assert ref['complete'] and set(current['methods'])==set(cfg['methods'])
    info=read(folder/'audit.json')['files']['base']
    for parent,d in [(base,ref),(root,current)]:
        assert d['protocol_sha256']==sha(parent/'protocol.json')
        assert d['audit_sha256']==sha(folder/'audit.json')
        assert sha(parent/name/'base.npz')==info['sha256']
    plans={'connected':ref['methods']['connected'],**current['methods']}
    entries={}
    ok={}
    for k in eps:
        row,ok[k],times=record(name,k,plans[k],info)
        entries[k]=row
        response[k].extend(times)
    common=set.intersection(*(set(v) for v in ok.values()))
    for k,row in entries.items():
        shared=[ok[k][x] for x in sorted(common)]
        matched[k].extend(shared)
        row.update(common=len(shared),common_rad=mean(shared) if shared else None)
        detail.append(row)
    if not all(r['planned'] for r in entries.values()):continue
    complete.append(entries)
    for k,offset in eps.items():
        costs={q:r['integrated_risk']+offset*r['nominal_rad'] for q,r in entries.items()}
        selected=min(costs,key=costs.get)
        assert abs(costs[k]-entries[k]['cost'])<=1e-6
        if k!='connected':
            assert entries[selected]['nominal_rad']>=pool[-1]['nominal_rad']-1e-7
        pool.append(dict(scene=name,epsilon=offset,source_epsilon=eps[selected],recovered=len(ok[selected]),
                         nominal_rad=entries[selected]['nominal_rad'],cost_saving=costs[k]-costs[selected]))
table('scenes.csv',detail)
table('pool.csv',pool)
print('Finished scenes',len(detail)//5,'all valid',len(complete))
summary=[]
if not complete:raise SystemExit(0)
ids=np.random.default_rng(733101).integers(len(complete),size=(20000,len(complete)))
for k,offset in eps.items():
    all_rows=[r for r in detail if r['epsilon']==offset]
    subset=[x[k] for x in complete]
    pooled=[r for r in pool if r['epsilon']==offset]
    changes=np.array([x[k]['recovered']-x['connected']['recovered'] for x in complete])
    lo,hi=np.percentile(changes[ids].mean(axis=1)*100/30,[2.5,97.5])
    gaps=[r['relative_gap'] for r in subset if r['relative_gap'] is not None]
    n=sum(r['recovered'] for r in subset)
    summary.append(dict(epsilon=offset,planned=sum(r['planned'] for r in all_rows),
        all_recovered=sum(r['recovered'] for r in all_rows),all_locks=sum(r['locks'] for r in all_rows),
        matched_tasks=len(subset),recovered=n,locks=30*len(subset),pct=n*100/(30*len(subset)),
        win=int(sum(changes>0)),tie=int(sum(changes==0)),loss=int(sum(changes<0)),
        gain_pp=changes.mean()*100/30,low_pp=lo,high_pp=hi,
        nominal_rad=mean(r['nominal_rad'] for r in subset),common=len(matched[k]),
        common_rad=mean(matched[k]) if matched[k] else None,
        mean_query_s=mean(r['query_s'] for r in all_rows),median_query_s=median(r['query_s'] for r in all_rows),
        median_response_ms=1000*median(response[k]),median_gap=median(gaps) if gaps else None,
        pool_recovered=sum(r['recovered'] for r in pooled),pool_rad=mean(r['nominal_rad'] for r in pooled),
        cheaper_peer=sum(r['cost_saving']>1e-6 for r in pooled)))
table('summary.csv',summary)
