"""Check nested covers and paired settings, then tabulate every pilot observation."""
from pathlib import Path
import hashlib, csv, json, statistics, math
import numpy as np

root=Path(__file__).resolve().parent
base=root.parent/'equal_refined/expanded'
def get(f):return json.loads(f.read_text())
def sha(f):return hashlib.sha256(f.read_bytes()).hexdigest()
def write(file,rows):
    with (root/file).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0],lineterminator='\n')
        w.writeheader()
        w.writerows(rows)
methods=['length','kinematic','collision','connected']
old=get(base/'nominal.json')['methods']
records=[]
graphs=[]
import sys
fallback='--fallback' in sys.argv
prefix='retry_' if fallback else ''
prior=None
for path in (base,root/'30',root/'50',root/'70'):
    if fallback and path.name in ['50','70']:path=root/'fallback'/path.name
    assert (path/'summary.json').exists()
    spec=get(path/'protocol.json')
    assert spec==get(base/'protocol.json')
    assert get(path/'pruning.json')==get(base/'pruning.json')
    geom=get(path/'geometry.json')
    check=get(path/'check.json')
    summary=get(path/'summary.json')
    graph=get(path/'retained.json')
    assert not check['collisions'] and geom['safe']==7473
    assert graph['retained_edges']==geom['edges'] and graph['retained_regions']==geom['nodes']
    if prior:
        with np.load(prior/'raw.npz') as a,np.load(path/'raw.npz') as b:
            for k in a.files:
                if k!='metadata':assert np.array_equal(a[k],b[k])
        assert check['hits']==geom['hits'] and geom['hits']*100>=int(path.name)*geom['safe']
    prior=path
    history=get(path/'recovery.json')
    assert all(sha(path/file)==h for file,h in history['sources'].items())
    plans=get(path/'nominal.json')
    assert set(plans['methods'])==set(old) and plans['graph']==geom['graph']
    locks=history['rows']
    common=set.intersection(*({(x['joint'],x['index']) for x in locks if x['method']==m and x['success']} for m in methods))
    stage='control' if path==base else path.name
    graphs.append(dict(level=stage,parents=check['regions'],hits=geom['hits'],safe=geom['safe'],
        coverage_pct=100*geom['hits']/geom['safe'],expansion_since_control_s=0 if path==base else check['expansion_s'],
        validation_s=check['validation_s'],sample_checks=check['sampled_configurations'],
        setup_s=geom['setup_s'],map_within_setup_s=geom['map_s'],pruning_s=geom['pruning_s'],
        nodes_before=graph['original_regions'],edges_before=graph['original_edges'],nodes=geom['nodes'],
        edges=geom['edges'],targets=geom['targets'],sampled_MiB=summary['sampled_peak_MiB'],
        all_queries_s=sum(m['query_s'] for m in plans['methods'].values()),cover_sha256=sha(path/'raw.npz'),
        graph_sha256=geom['graph'],hull_sha256=geom['hulls']))
    for idx,m in enumerate(methods,1):
        v=plans['methods'][m]
        assert v['hull_targets_sha256']==geom['hulls']
        assert all(v[k]==old[m][k] for k in ('solver_settings','stage2_solver_settings'))
        ts=[r for r in locks if r['method']==m]
        if not v['success']:
            assert not ts
        else:
            assert v['graph_membership_valid'] and v['cost_valid']
            assert len(ts)==70 and {(r['index'],r['joint']) for r in ts}=={(i,j) for i in range(1,11) for j in range(1,8)}
        good=[r for r in ts if r['success']]
        for r in good:
            assert abs(r['length']-sum(math.dist(x,y) for x,y in zip(r['waypoints'],r['waypoints'][1:])))<1e-6
            assert max(abs(q[r['joint']-1]-r['q'][r['joint']-1]) for q in r['waypoints'])<1e-7
        records.append(dict(level=stage,method='M'+str(idx),status=v['status'],retry='retry' in v,initial_s=v.get('first_query_s',v['query_s']),retry_s=v.get('retry_query_s'),nominal_rad=v.get('length'),cost=v.get('cost'),
            query_s=v['query_s'],gap1=v.get('stage1_quality',{}).get('relative_gap'),gap2=v.get('quality',{}).get('relative_gap'),
            paths1=v.get('stage1_rounding_diagnostics',{}).get('rounded_path_count'),
            paths2=v.get('stage2_rounding_diagnostics',{}).get('rounded_path_count'),
            locks=len(ts),success=len(good),pct=100*len(good)/len(ts) if ts else None,
            success_mean_rad=statistics.mean(t['length'] for t in good) if good else None,
            common_n=len(common),common_rad=statistics.mean(t['length'] for t in good if (t['joint'],t['index']) in common) if common else None,
            long_count=sum(t['length']>1 for t in good),median_ms=statistics.median(t['seconds']*1000 for t in ts) if ts else None,
            false_positive=sum(t['predicted'] and not t['success'] for t in ts),
            false_negative=sum(t['success'] and not t['predicted'] for t in ts)))
write(prefix+'graph.csv',graphs)
write(prefix+'methods.csv',records)
for g in graphs:
    print(g['level'],g['coverage_pct'],[(r['method'],r['success'],r['false_positive'],r['false_negative']) for r in records if r['level']==g['level']])
