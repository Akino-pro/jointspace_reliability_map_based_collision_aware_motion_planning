"""Diagnostic protocol: default solve first, then tighter restriction only on failure."""
from pathlib import Path
from hashlib import sha256
import json,shutil,sys,csv
root=Path(__file__).resolve().parent
level=sys.argv[1]
base=root/level
retry=root/'tight'/level
out=root/'fallback'/level
out.mkdir(parents=True,exist_ok=True)
def load(folder,f):return json.loads((folder/f).read_text())
a,b=[load(p,'geometry.json') for p in (base,retry)]
assert all(a[k]==b[k] for k in ('graph','hulls','input_graph','input_hulls'))
for name in ['raw.npz','protocol.json','pruning.json']:
    assert (base/name).read_bytes()==(retry/name).read_bytes()
for name in ['raw.npz','protocol.json','pruning.json','check.json','geometry.json','retained.json']:
    shutil.copyfile(base/name,out/name)
nom=load(base,'nominal.json')
second=load(retry,'nominal.json')
assert second['graph']==nom['graph']==a['graph']
original=load(base,'recovery.json')
assert all(sha256((base/k).read_bytes()).hexdigest()==v for k,v in original['sources'].items())
for method,m in list(nom['methods'].items()):
    if m['success']:continue
    r=second['methods'][method]
    assert r['success'] and r['cost_valid'] and r['graph_membership_valid']
    assert r['hull_targets_sha256']==a['hulls']
    assert r['solver_settings']==m['solver_settings'] and r['stage2_solver_settings']==m['stage2_solver_settings']
    assert not any(x['method']==method for x in original['rows'])
    nom['methods'][method]=dict(r,retry=load(retry,'restriction.json'),first_status=m['status'],
                               first_query_s=m['query_s'],retry_query_s=r['query_s'],query_s=r['query_s']+m['query_s'])
(out/'nominal.json').write_text(json.dumps(nom,indent=2))
if not (out/'recovery.json').exists():
    original['sources']['nominal.json']=sha256((out/'nominal.json').read_bytes()).hexdigest()
    (out/'recovery.json').write_text(json.dumps(original))
    (out/'memory.csv').write_text((base/'memory.csv').read_text()+(retry/'memory.csv').read_text())
