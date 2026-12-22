"""Audit paired pruning runs and build paper tables without changing raw outputs."""
import csv, json, math, hashlib, statistics
from pathlib import Path

root=Path(__file__).resolve().parent
methods=['length','kinematic','collision','connected']
def read(p): return json.loads(p.read_text())
def sha(p): return hashlib.sha256(p.read_bytes()).hexdigest()
def table(file,rows):
    with (root/file).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0],lineterminator='\n')
        w.writeheader()
        w.writerows(rows)

base=read(root/'geometry.json')
baseline=read(root/'nominal.json')['methods']
runs=[root]+sorted(p.parent for p in root.glob('*/pruning.json'))
protocol=read(root/'pruning_protocol.json')
assert len(runs)==1+len(protocol['variants'])
records=[]
graphs=[]
for d in runs:
    pruned=d!=root
    geo=read(d/'geometry.json')
    rep=read(d/'retained.json') if pruned else {}
    nom=read(d/'nominal.json')
    assert set(nom['methods'])==set(methods) and nom['graph']==geo['graph']
    assert geo.get('input_graph',geo['graph'])==base['graph']
    assert geo.get('input_hulls',geo['hulls'])==base['hulls']
    assert all(sha(root/f)==sha(d/f) for f in ('raw.npz','protocol.json','check.json'))
    if pruned:
        assert [rep['method'],rep['alpha'],rep['trials_per_target']] in protocol['variants']
        assert rep['seed']==protocol['pruning_seed']
        assert set(rep['objectives'])==set(methods)
        assert len(set(map(tuple,rep['original_transitions'])))==geo['edges']
        assert len(set(rep['retained_original_region_indices']))==geo['nodes']
        assert all(0<=j<base['nodes'] for j in rep['retained_original_region_indices'])
        assert all(t['reachable'] for v in rep['objectives'].values() for t in v['targets'])
    recovery=read(d/'recovery.json')
    assert all(sha(d/k)==v for k,v in recovery['sources'].items())
    mem=list(csv.reader((d/'memory.csv').open()))
    build=read(d/'check.json')
    offline=sum(v.get('representative',{}).get('seconds',0) for v in rep.get('objectives',{}).values())
    run=dict(variant=d.name if pruned else 'baseline',pruner=rep.get('method','none'),
        alpha=rep.get('alpha'),attempts_per_target=rep.get('trials_per_target'),pruning_seed=rep.get('seed'),
        nodes=geo['nodes'],edges=geo['edges'],targets=geo['targets'],cover_build_s=build['build_s'],
        cover_validation_s=build['validation_s'],setup_s=geo['setup_s'],map_in_setup_s=geo['map_s'],
        pruning_including_build_s=geo.get('pruning_s',0),representative_build_s=offline,
        peak_sampled_MiB=max(int(r[2]) for r in mem)/2**20,min_available_GiB=min(int(r[1]) for r in mem)/2**20)
    graph=dict(**run,graph_sha256=geo['graph'],target_sha256=geo['hulls'])
    locks={}
    for name,m in nom['methods'].items():
        assert m['hull_targets_sha256']==geo['hulls']
        assert all(m[k]==baseline[name][k] for k in ('solver_settings','stage2_solver_settings'))
        trials=[r for r in recovery['rows'] if r['method']==name]
        assert len(trials)==(70 if m['success'] else 0)
        if m['success']:
            assert m['graph_membership_valid'] and m['cost_valid']
            assert {(v['index'],v['joint']) for v in trials}=={(k,j) for k in range(1,11) for j in range(1,8)}
        locks[name]={(r['index'],r['joint']):r for r in trials if r['success']}
    common=set.intersection(*(set(x) for x in locks.values()))
    for i,name in enumerate(methods,1):
        m=nom['methods'][name]
        settings=m['solver_settings']
        trials=[r for r in recovery['rows'] if r['method']==name]
        good=locks[name]
        for r in good.values():
            length=sum(math.dist(x,y) for x,y in zip(r['waypoints'],r['waypoints'][1:]))
            assert abs(length-r['length'])<1e-6
        vals=rep.get('objectives',{}).get(name,{})
        slp=vals.get('representative',{}).get('optimization',{})
        accepted=[v['sampled_paths'] for v in vals.get('targets',[]) if 'sampled_paths' in v]
        records.append(dict(**run,method=f'M{i}',epsilon=read(d/'protocol.json')['epsilon'],
            slp_status=slp.get('status'),slp_iterations=slp.get('iterations'),
            representative_successes=sum(accepted) if accepted else None,
            own_nodes=vals.get('retained_regions'),own_edges=vals.get('retained_edges'),
            stage_paths=settings['max_rounded_paths'],stage_trials=settings['max_rounding_trials'],
            seed1=settings['rounding_seed'],seed2=m['stage2_solver_settings']['rounding_seed'],
            actual_paths_1=m.get('stage1_rounding_diagnostics',{}).get('rounded_path_count'),
            actual_paths_2=m.get('stage2_rounding_diagnostics',{}).get('rounded_path_count'),
            status=m['status'],query_s=m['query_s'],cost=m.get('cost'),nominal_rad=m.get('length'),
            success=len(good),locks=len(trials),rate_pct=100*len(good)/len(trials) if trials else None,
            successful_rad=statistics.mean(v['length'] for v in good.values()) if good else None,
            common_locks=len(common),common_rad=statistics.mean(good[k]['length'] for k in common) if common else None,
            recovery_median_ms=statistics.median(v['seconds'] for v in trials)*1000 if trials else None,
            prediction_errors=sum(v['success']!=v['predicted'] for v in trials)))
    graph['four_queries_s']=sum(m['query_s'] for m in nom['methods'].values())
    graph['prepared_and_pruning_s']=graph['four_queries_s']+run['pruning_including_build_s']
    graphs.append(graph)
table('pruning_metrics.csv',records)
table('pruning_graphs.csv',graphs)
