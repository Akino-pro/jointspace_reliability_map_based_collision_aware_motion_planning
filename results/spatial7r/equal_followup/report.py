"""Verify paired experiments and compute event-level and scene-level summaries."""
from pathlib import Path
import csv, json, hashlib
from statistics import mean, median
from collections import defaultdict
root=Path(__file__).resolve().parent
old=root.parent/'equal_independent'
names=['length','kinematic','collision','connected']
def read(p):
    return json.loads(p.read_text())
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()
def table(name,rows):
    with (root/name).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
def avg(a):
    return mean(a) if a else None
def events(p,source,file):
    data=read(p/file)
    for f,h in data['sources'].items():
        assert digest((source if f=='nominal.json' else p)/f)==h
    rows={(x['method'],x['index'],x['joint']):x for x in data['rows']}
    assert len(rows)==len(data['rows'])
    return rows
offline=[]
online=[]
pool=defaultdict(list)
matched=defaultdict(list)
for i in range(5):
    p=root/str(i)
    base=old/str(i)
    c=read(p/'check.json')
    g=read(p/'geometry.json')
    r=read(p/'retained.json')
    assert read(p/'protocol.json')['nominal_parents']==2
    assert read(p/'protocol.json')['design_sha256']==digest(root/'design.json')
    assert (p/'summary.json').exists(), f'Scene {i} still running'
    assert not c['collisions'] and c['hits']/c['safe']>=.30
    assert g['hits']==c['hits'] and g['safe']==c['safe']
    assert read(base/'geometry.json')['safe']==c['safe']
    offline.append(dict(scene=i,regions=c['regions'],coverage=c['hits']/c['safe'],
        samples=c['sampled_configurations'],expansion_s=c['expansion_s'],validation_s=c['validation_s'],
        setup_including_map_s=g['setup_s'],map_s=g['map_s'],prune_s=g['pruning_s'],
        nodes_before=r['original_regions'],nodes=g['nodes'],edges_before=r['original_edges'],edges=g['edges'],
        **read(p/'screen.json')['counts']))
    original=events(base,base,'recovery.json')
    for variant,path,source,file in [('original',base,base,'recovery.json'),('fixed',p,base,'fixed.json'),('replanned',p,p,'recovery.json')]:
        rows=events(path,source,file)
        plans=read(source/'nominal.json')
        assert plans['graph']==read(source/'geometry.json')['graph']
        if variant=='fixed':
            assert set(rows)==set(original) and all(x['q']==original[k]['q'] for k,x in rows.items())
        common=set.intersection(*({(k,j) for (name,k,j),x in rows.items() if name==m and x['success']} for m in names))
        for m in names:
            a=plans['methods'][m]
            assert a['hull_targets_sha256']==read(source/'geometry.json')['hulls']
            t=[x for key,x in rows.items() if key[0]==m]
            assert {(x['index'],x['joint']) for x in t}==({(k,j) for k in range(1,11) for j in range(1,8)} if a['success'] else set())
            ok=[x['length'] for x in t if x['success']]
            both=[x['length'] for x in t if (x['index'],x['joint']) in common]
            pool[variant,m]+=t
            matched[variant,m]+=both
            online.append(dict(scene=i,variant=variant,method=m,successes=len(ok),locks=len(t),
                gained=sum(x['success'] and not original[m,x['index'],x['joint']]['success'] for x in t),
                lost=sum(not x['success'] and original[m,x['index'],x['joint']]['success'] for x in t),
                successful_rad=avg(ok),common=len(both),common_rad=avg(both),nominal_rad=a.get('length'),
                query_s=None if variant=='fixed' else a['query_s'],retry=a['retry'],gap=(a.get('quality') or {}).get('relative_gap'),
                fp=sum(x['predicted'] and not x['success'] for x in t),fn=sum(x['success'] and not x['predicted'] for x in t)))
table('offline.csv',offline)
table('online.csv',online)
summary=[]
for (variant,m),t in pool.items():
    a=[x for x in online if x['variant']==variant and x['method']==m]
    ok=[x['length'] for x in t if x['success']]
    summary.append(dict(variant=variant,method=m,successes=len(ok),locks=len(t),nominal_rad=avg([x['nominal_rad'] for x in a if x['locks']]),
        successful_rad=avg(ok),common=len(matched[variant,m]),common_rad=avg(matched[variant,m]),
        mean_query_s=avg([x['query_s'] for x in a if x['query_s'] is not None]),
        median_response_ms=median(x['seconds'] for x in t)*1000,
        **{k:sum(x[k] for x in a) for k in ['gained','lost','fp','fn','retry']}))
table('aggregate.csv',summary)
budget=[]
for p in (old/'1',root/'budget'):
    a=read(p/'nominal.json')['methods']['connected']
    assert a['graph_task_sha256']==read(old/'1/nominal.json')['methods']['connected']['graph_task_sha256']
    t=[x for x in events(p,p,'recovery.json').values() if x['method']=='connected']
    assert len(t)==70
    budget.append(dict(paths=a['solver_settings']['max_rounded_paths'],trials=a['solver_settings']['max_rounding_trials'],
        cost=a['cost'],gap=a['quality']['relative_gap'],query_s=a['query_s'],nominal_rad=a['length'],successes=sum(x['success'] for x in t)))
table('budget.csv',budget)
# Sum simultaneous service samples per observed second. Do not double count
# scenes whose workers already share the same cgroup.
memory=defaultdict(int)
available=[]
for f in [root/'memory.csv',*root.glob('*/memory.csv')]:
    with f.open() as stream:
        for timestamp,kib,b in csv.reader(stream):
            memory[timestamp]+=int(b)
            available.append(int(kib))
(root/'resources.json').write_text(json.dumps(dict(sampled_peak_MiB=max(memory.values())/2**20,
    minimum_available_GiB=min(available)/2**20),indent=2)+'\n')
