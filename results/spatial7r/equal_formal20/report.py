"""Recalculate the formal equal-link 7R tables from completed scenes."""
import csv
import random
from statistics import quantiles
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
scenes = []
memory=list(csv.reader((root/'memory.csv').open()))
def med(a):
    return median(a) if a else None

def interval(diff):
    if not diff:return None
    rng=random.Random(733100)
    means=[100*sum(rng.choices(diff,k=len(diff)))/(70*len(diff)) for _ in range(20000)]
    qs=quantiles(means,n=40,method='inclusive')
    return [qs[0],qs[-1]]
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
    initial=json.loads((root/'base'/p.name/'check.json').read_text())
    assert not initial['collisions'] and initial['regions']==cfg['nominal_parents']
    assert c['hits']==g['hits'] and c['safe']==g['safe'] and c['hits']/c['safe']>=.3
    assert cfg['index']==i and all(screen['counts'].values())
    assert len(data['rows'])==sum(m['success'] for m in nom['methods'].values())*70
    wall={stage:float(seconds) for stage,seconds,rc in csv.reader((p/'timing.csv').open()) if rc=='0'}
    offline.append(dict(scene=i, regions=c['regions'], checks=c['sampled_configurations'], collisions=c['collisions'],
        initial_regions=initial['regions'], initial_hits=c['initial_hits'],
        build_s=initial['build_s'],initial_validation_s=initial['validation_s'], expansion_s=c['expansion_s'],
        grow_wall_s=wall['grow'], validation_s=c['validation_s'], map_s=g['map_s'], setup_including_map_s=g['setup_s'],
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
            successes=len(ok), locks=len(trials), successful_rad=average(ok), common=len(both), common_rad=average(both),common_median_rad=med(both),success_median_rad=med(ok),
            median_ms=1000*median(x['seconds'] for x in trials) if trials else None,
            fp=sum(x['predicted'] and not x['success'] for x in trials),
            fn=sum(not x['predicted'] and x['success'] for x in trials)))
    scores.append(counts)
    scenes.append(dict(scene=i,**{m:counts.get(m) for m in names},common=len(common),
                       **{'M4_minus_'+m:counts['connected']-counts[m] if m in counts and 'connected' in counts else None
                          for m in names[:-1]}))

table('intake.csv', intake)
table('offline.csv', offline)
table('online.csv', online)
table('scenes.csv', scenes)
summary = {}
for m in names:
    t=events[m]
    a=[x for x in online if x['method']==m]
    diff=[s['connected']-s[m] for s in scores if m in s and 'connected' in s]
    summary[m]=dict(plans=sum(bool(x['locks']) for x in a),
        M4_difference_pp=100*mean(diff)/70 if diff else None, M4_scene_bootstrap95_pp=interval(diff),
        median_nominal_rad=med([x['nominal_rad'] for x in a if x['locks']]),
        median_query_s=med([x['query_s'] for x in a]),
        common_median_rad=med(paired[m]),successful_median_rad=med([x['length'] for x in t if x['success']]),
        common_over_1_rad=sum(x>1 for x in paired[m]),successes=sum(x['success'] for x in t), locks=len(t), retries=sum(x['retry'] for x in a),
        nominal_rad=average([x['nominal_rad'] for x in a if x['locks']]), query_s=average([x['query_s'] for x in a]),
        successful_rad=average([x['length'] for x in t if x['success']]), common_rad=average(paired[m]),
        median_ms=1000*median(x['seconds'] for x in t) if t else None,
        fp=sum(x['fp'] for x in a), fn=sum(x['fn'] for x in a),
        M4_wins_ties_losses=[sum(d>0 for d in diff),diff.count(0),sum(d<0 for d in diff)])
if scores:summary['connected'].pop('M4_scene_bootstrap95_pp')
metrics=['build_s','initial_validation_s','expansion_s','validation_s','grow_wall_s','setup_including_map_s','map_s','pruning_s','coverage','nodes_after','edges_after']
report=dict(offline={k:{'mean':mean(t),'median':median(t),'min':min(t),'max':max(t)}
                   for k in metrics if (t:=[x[k] for x in offline])},completed=len(scores), common=len(paired['length']), methods=summary,
    sampled_peak_MiB=max(int(x[2]) for x in memory)/2**20, minimum_available_GiB=min(int(x[1]) for x in memory)/2**20)
(root/'aggregate.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
print(len(scores),'complete,',sum(x['status']=='excluded' for x in intake),'excluded')

# Balanced four-method comparison. Keep the full intake and pairwise tables above.
balanced={row['scene'] for row in scenes if all(row[m] is not None for m in names)}
comparisons=[]
for m in names:
    a=[x for x in online if x['method']==m and x['scene'] in balanced]
    if not a:continue
    diff=[s['connected']-s[m] for s in scenes if s['scene'] in balanced]
    ci=interval(diff)
    comparisons.append(dict(method=m,scenes=len(a),successes=sum(x['successes'] for x in a),
        locks=70*len(a),recovery_pct=100*mean(x['successes'] for x in a)/70,
        nominal_mean_rad=mean(x['nominal_rad'] for x in a),nominal_median_rad=median(x['nominal_rad'] for x in a),
        matched_locks=len(paired[m]),matched_mean_rad=average(paired[m]),matched_median_rad=med(paired[m]),
        query_mean_s=mean(x['query_s'] for x in a),query_median_s=median(x['query_s'] for x in a),
        M4_wins=sum(v>0 for v in diff),ties=diff.count(0),M4_losses=sum(v<0 for v in diff),
        M4_gain_pp=100*mean(diff)/70,low_pp=ci[0],high_pp=ci[1]))
table('balanced.csv',comparisons)

# Compare binary agreement and path geometry even when scene totals tie.
agreement=[]
joint=[]
for m in names:
    for j in range(1,8):
        trials=[x for x in events[m] if x['joint']==j]
        if trials:
            joint.append(dict(method=m,joint=j,successes=sum(x['success'] for x in trials),locks=len(trials),
                              fp=sum(x['predicted'] and not x['success'] for x in trials),
                              fn=sum(x['success'] and not x['predicted'] for x in trials)))
for row in scenes:
    i=row['scene']
    if row['kinematic'] is None or row['collision'] is None:continue
    p=root/str(i)
    methods=json.loads((p/'nominal.json').read_text())['methods']
    trials=json.loads((p/'recovery.json').read_text())['rows']
    a,b=[{(x['index'],x['joint']):x for x in trials if x['method']==m} for m in names[1:3]]
    assert a.keys()==b.keys()
    import math
    agreement.append(dict(scene=i,weight_differences=json.loads((p/'screen.json').read_text())['counts']['kinematic_collision'],
        M2_rad=methods['kinematic']['length'],M3_rad=methods['collision']['length'],
        max_arc_position_delta_rad=max(math.dist(x['q'],b[k]['q']) for k,x in a.items()),
        different_labels=sum(x['success']!=b[k]['success'] for k,x in a.items()),
        count_difference=row['collision']-row['kinematic']))
table('M2_M3.csv',agreement)
table('joints.csv',joint)
