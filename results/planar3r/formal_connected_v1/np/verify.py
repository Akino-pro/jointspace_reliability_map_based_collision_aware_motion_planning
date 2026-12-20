"""Check paired records and report timing distributions without changing inputs."""
import csv, json, sys
from collections import Counter
from pathlib import Path
import numpy as np
root = Path(__file__).resolve().parent
protocol = json.loads((root/'protocol.json').read_text())
assert len(protocol['scenes']) == 30 and protocol['require_goal_sample'] and protocol['connectivity_map']
expected = {(j, f/11) for j in (1,2,3) for f in range(1,11)}
methods = ('reliability','length_only')
paired = []
complete = []
for name in protocol['scenes']:
    path = root/(name+'.json')
    if not path.exists():
        continue
    d = json.loads(path.read_text())
    if not d['complete']:
        continue
    assert name == d['scene'] and set(d['methods']) == set(methods)
    a,b = [d['methods'][k] for k in methods]
    for key in ('region_count','edge_count','hull_targets_sha256'):
        assert a.get(key) == b.get(key), (name,key)
    if not b.get('geometry_cache_hit'):
        print('Inspect cache',name)
    for k,m in zip(methods,(a,b)):
        t = m['recovery']
        assert m['mosek_threads']==2
        if m['success']:
            assert len(t)==30 and {(x['failed_joint'],x['progress_fraction']) for x in t}==expected
            assert all('slice_success' in x and x['total_online_seconds']>=0 for x in t)
            assert m['solver_name']=='MOSEK' and m['require_goal_sample']
        else:
            assert not t
            print('Nominal failure',name,k,m['status'])
    complete.append(d)
    if a['success'] and b['success']:
        paired.append(d)
print('Complete',len(complete),'paired',len(paired))
if '--final' in sys.argv:
    assert len(complete)==30
    for f in ('summary.csv','obstacle_summary.csv'):
        assert len(list(csv.DictReader((root/f).open())))==60
def timing(key,values):
    if values:
        print(key,*(round(float(x),5) for x in np.percentile(values,[50,95,100])))
print('Timing in seconds: median p95 max')
for k in methods:
    ms = [d['methods'][k] for d in paired]
    ts = [t for m in ms for t in m['recovery']]
    print(k,'wins / paired trials',sum(t['success'] for t in ts),len(ts))
    for j in (1,2,3):
        trials = [t for t in ts if t['failed_joint']==j]
        print('joint, slice, total, attempts',j,sum(t['slice_success'] for t in trials),sum(t['success'] for t in trials),len(trials))
    print('fallback',Counter(t['fallback_status'] for t in ts if 'fallback_status' in t))
    for key in ('geometry_seconds','stage1_seconds','stage2_seconds'):
        timing(key,[m[key] for m in ms if key in m])
    for key in ('slice_seconds','fallback_seconds','total_online_seconds'):
        timing(key,[t[key] for t in ts if key in t])
diff = [sum(t['success'] for t in d['methods'][methods[0]]['recovery'])-sum(t['success'] for t in d['methods'][methods[1]]['recovery']) for d in paired]
print('Scene wins/ties/losses',sum(x>0 for x in diff),diff.count(0),sum(x<0 for x in diff))
