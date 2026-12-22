"""Recalculate the bounded 7R pilot tables from completed scenes."""
import csv
import hashlib
import json
from pathlib import Path
from statistics import mean, median

root = Path(__file__).resolve().parent
names = ['length', 'kinematic', 'collision', 'connected']
intake, offline, online, memory = [], [], [], []
events = {m: [] for m in names}
paired = {m: [] for m in names}
scores = []
def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def average(x):
    return mean(x) if x else None

def table(file, rows):
    if rows:
        with (root/file).open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]), lineterminator='\n')
            w.writeheader()
            w.writerows(rows)

for p in sorted((p for p in root.iterdir() if p.name.isdigit()), key=lambda p:int(p.name)):
    def read(file):
        return json.loads((p/(file+'.json')).read_text())
    i = int(p.name)
    excluded = p/'excluded.txt'
    done = (p/'summary.json').is_file()
    intake.append(dict(scene=i, status='excluded' if excluded.exists() else 'complete' if done else 'pending',
                       reason=excluded.read_text().strip() if excluded.exists() else ''))
    if (p/'memory.csv').exists():
        with (p/'memory.csv').open() as f:
            memory.extend(csv.reader(f))
    if not done:
        continue
    assert not excluded.exists()
    cfg, c, g, r, screen, nom, data = map(read, ['protocol','check','geometry','retained','screen','nominal','recovery'])
    assert cfg['design_sha256']==digest(root/'design.json') and cfg['lock_probabilities']==[1/7]*7
    assert all(digest(p/f)==h for f,h in data['sources'].items())
    assert screen['eligible'] and nom['graph']==g['graph']==screen['graph'] and not c['collisions']
    assert set(nom['methods'])==set(names) and g['hulls']==screen['hulls']
    offline.append(dict(scene=i, regions=c['regions'], checks=c['sampled_configurations'], collisions=c['collisions'],
        build_s=c['build_s'], validation_s=c['validation_s'], map_s=g['map_s'], setup_including_map_s=g['setup_s'],
        pruning_s=g['pruning_s'], hits=g['hits'], safe=g['safe'], coverage=g['hits']/g['safe'],
        boxes=sum(g['local_boxes']), nodes_before=r['original_regions'], nodes_after=g['nodes'],
        edges_before=r['original_edges'], edges_after=g['edges'], targets=g['targets'], **screen['counts']))
    rows = {m:[x for x in data['rows'] if x['method']==m] for m in names}
    key = lambda x:(x['index'],x['joint'])
    common = set.intersection(*({key(x) for x in rows[m] if x['success']} for m in names))
    counts = {}
    for m, plan in nom['methods'].items():
        assert plan['hull_targets_sha256']==g['hulls']
        for s in ['solver_settings','stage2_solver_settings']:
            opts = plan[s]
            assert (opts['max_rounded_paths'],opts['max_rounding_trials'],opts['rounding_seed'])==(100,150,0)
        trials = rows[m]
        if plan['success']:
            assert plan['collision_free'] and plan['graph_membership_valid'] and plan['cost_valid']
            assert len(trials)==70 and {key(x) for x in trials}=={(k,j) for k in range(1,11) for j in range(1,8)}
        else:
            assert not trials
        ok = [x['length'] for x in trials if x['success']]
        both = [x['length'] for x in trials if key(x) in common]
        events[m].extend(trials)
        paired[m].extend(both)
        if trials:
            counts[m]=len(ok)
        online.append(dict(scene=i, method=m, status=plan['status'], retry=plan['retry'], query_s=plan['query_s'],
            nominal_rad=plan.get('length'), cost=plan.get('cost'), relative_gap=(plan.get('quality') or {}).get('relative_gap'),
            successes=len(ok), locks=len(trials), successful_rad=average(ok), common=len(both), common_rad=average(both),
            median_ms=1000*median(x['seconds'] for x in trials) if trials else None,
            fp=sum(x['predicted'] and not x['success'] for x in trials),
            fn=sum(not x['predicted'] and x['success'] for x in trials)))
    scores.append(counts)

table('intake.csv', intake)
table('offline.csv', offline)
table('online.csv', online)
summary = {}
for m in names:
    t=events[m]
    a=[x for x in online if x['method']==m]
    diff=[s['connected']-s[m] for s in scores if m in s and 'connected' in s]
    summary[m]=dict(successes=sum(x['success'] for x in t), locks=len(t), retries=sum(x['retry'] for x in a),
        nominal_rad=average([x['nominal_rad'] for x in a if x['locks']]), query_s=average([x['query_s'] for x in a]),
        successful_rad=average([x['length'] for x in t if x['success']]), common_rad=average(paired[m]),
        median_ms=1000*median(x['seconds'] for x in t) if t else None,
        fp=sum(x['fp'] for x in a), fn=sum(x['fn'] for x in a),
        M4_wins_ties_losses=[sum(d>0 for d in diff),diff.count(0),sum(d<0 for d in diff)])
report=dict(completed=len(scores), common=len(paired['length']), methods=summary,
    sampled_peak_MiB=max(int(x[2]) for x in memory)/2**20, minimum_available_GiB=min(int(x[1]) for x in memory)/2**20)
(root/'aggregate.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
print(scores)
