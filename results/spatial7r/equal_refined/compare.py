"""Validate paired settings, coverage denominators and per-lock results."""
import csv, hashlib, json, statistics
from pathlib import Path
import numpy as np
root=Path(__file__).resolve().parent
control=root.parent/'equal_pilot'/'centers_1.2_100'
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def write(f,rows):
    with (root/f).open('w') as stream:
        w=csv.DictWriter(stream,fieldnames=rows[0],lineterminator='\n')
        w.writeheader();w.writerows(rows)
def get(p):
    d=read(p/'recovery.json')
    assert all(sha(p/k)==v for k,v in d['sources'].items())
    rows=d['rows']
    result={(x['method'],x['index'],x['joint']):x for x in rows}
    assert len(result)==len(rows)==280
    return result
base=read(control/'protocol.json')
pruning=read(control/'pruning.json')
ref=read(control/'nominal.json')['methods']
growth=read(root/'expanded/growth.json')
assert sha(root/'fine/raw.npz')==sha(control/'raw.npz')==growth['source']
assert sha(root/'expanded/raw.npz')==sha(root/'fixed/raw.npz')
assert sha(root/'fixed/nominal.json')==sha(root/'fine/nominal.json')
with np.load(root/'fine/raw.npz') as a,np.load(root/'expanded/raw.npz') as b:
    for k in ['A_0','b_0','A_1','b_1']:assert np.array_equal(a[k],b[k])
rows=[]; changes=[]
for stage,p in [('coarse',control),('fine',root/'fine'),('fixed',root/'fixed'),('expanded',root/'expanded')]:
    spec=read(p/'protocol.json')
    assert all(spec[k]==v for k,v in base.items())
    if stage!='fixed':assert read(p/'pruning.json')==pruning
    g=read(p/'geometry.json')
    cov=read(root/'expanded/geometry.json') if stage=='fixed' else g
    assert not read(p/'check.json')['collisions']
    ns=read(p/'nominal.json')
    assert g['graph']==ns['graph']
    replay=get(p)
    summary=read(p/'summary.json')
    matched=set.intersection(*({k[1:] for k,v in replay.items() if k[0]==name and v['success']} for name in ref))
    for i,(name,m) in enumerate(ns['methods'].items(),1):
        assert m['success'] and m['cost_valid'] and m['graph_membership_valid']
        assert all(m[k]==ref[name][k] for k in ('solver_settings','stage2_solver_settings'))
        trials=[r for k,r in replay.items() if k[0]==name]
        assert len(trials)==70
        success=[t for t in trials if t['success']]
        assert len(success)==summary[name]['success']
        rows.append(dict(stage=stage,method='M'+str(i),trace_step=spec.get('map_step',.025),
            covered=cov['hits'],safe=cov['safe'],cover_pct=100*cov['hits']/cov['safe'],
            nodes=g['nodes'],edges=g['edges'],map_s=g['map_s'] if stage!='fixed' else None,
            setup_incl_map_s=g['setup_s'] if stage!='fixed' else None,
            pruning_s=g['pruning_s'] if stage!='fixed' else None,
            query_s=m['query_s'] if stage!='fixed' else None,
            length=m['length'],cost=m['cost'],gap1=m['stage1_quality']['relative_gap'],
            gap2=m['quality']['relative_gap'],paths1=m['stage1_rounding_diagnostics']['rounded_path_count'],
            paths2=m['stage2_rounding_diagnostics']['rounded_path_count'],locks=len(trials),success=len(success),rate=100*len(success)/len(trials),
            common_n=len(matched),common_rad=statistics.mean(replay[name,k,j]['length'] for k,j in matched) if matched else None,
            recovery_rad=statistics.mean(r['length'] for r in success),
            median_ms=statistics.median(r['seconds']*1000 for r in trials),
            mismatches=sum(r['predicted']!=r['success'] for r in trials),peak_MiB=summary['sampled_peak_MiB']))
    if stage=='fine':old=replay
    if stage=='fixed':
        for k,r in replay.items():
            assert r['q']==old[k]['q']
            if r['success']!=old[k]['success']:
                changes.append(dict(method=k[0],position=k[1],joint=k[2],before=old[k]['status'],after=r['status']))
write('comparison.csv',rows)
if changes:write('changed_locks.csv',changes)
for r in rows:print(r['stage'],r['method'],r['success'],r['mismatches'],round(r['length'],4))
paired=[]
for pair in ('fixed','expanded'):
    new=get(root/pair)
    for name in ref:
        ids=[k for k in old if k[0]==name]
        common=[k for k in ids if old[k]['success'] and new[k]['success']]
        gain=[k for k in ids if not old[k]['success'] and new[k]['success']]
        loss=[k for k in ids if old[k]['success'] and not new[k]['success']]
        def mean(data,keys):
            return statistics.mean(data[k]['length'] for k in keys) if keys else None
        paired.append(dict(pair=pair,method=name,common=len(common),gains=len(gain),losses=len(loss),
            common_old_rad=mean(old,common),common_new_rad=mean(new,common),
            gained_rad=mean(new,gain),lost_rad=mean(old,loss),
            long_common=sum(new[k]['length']>1 for k in common),long_gained=sum(new[k]['length']>1 for k in gain)))
write('paired_recovery.csv',paired)
