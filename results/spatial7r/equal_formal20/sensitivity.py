"""Separate solver-form diagnostic. Never overwrite nominal or primary counts."""
import json
from pathlib import Path
root=Path(__file__).resolve().parent
def read(path):return json.loads(path.read_text())
a=read(root/'aggregate.json')
assert a['completed']==20
results={}
for m,r in a['methods'].items():
    missing=[]
    counts=[]
    for p in sorted(root.glob('[0-9]*')):
        if not (p/'summary.json').exists():continue
        entry=read(p/'summary.json')[m]
        if 'locks' in entry:
            counts.append(entry['success'])
        else:
            diag=root/'diagnostic'/p.name
            primary=read(p/'nominal.json')
            dual=read(diag/'nominal.json')
            assert primary['graph']==dual['graph']
            assert all(primary['methods'][m][k]==dual['methods'][m][k] for k in ['graph_task_sha256','hull_targets_sha256'])
            assert dual['methods'][m]['success']
            rows=read(diag/(m+'.json'))
            assert len(rows)==70 and len({(x['index'],x['joint']) for x in rows})==70
            counts.append(sum(x['success'] for x in rows))
            missing.append(dict(scene=int(p.name),dual_successes=counts[-1]))
    results[m]=dict(primary_successes=r['successes'],primary_locks=r['locks'],diagnostic_additions=missing,
                    sensitivity_successes=sum(counts),sensitivity_locks=70*len(counts))
(root/'sensitivity.json').write_text(json.dumps(results,indent=2)+'\n')
