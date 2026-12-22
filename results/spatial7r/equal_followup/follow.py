"""Paired expansion experiment and separate same-graph M4 budget check."""
from pathlib import Path
import json, os, shutil, subprocess, sys, time
out=Path(os.environ['EQUAL7R_OUTPUT']).resolve()
root=out.parent
old=root.parent/'equal_independent'
pilot=root.parent/'equal_pilot'
budget=out.name=='budget'
base=old/('1' if budget else out.name)
def read(p):
    return json.loads(p.read_text())
def run(stage,script,*args):
    if (out/(stage+'.done')).exists():return
    print(time.ctime(),stage,flush=True)
    with (out/(stage+'.log')).open('a') as f:
        subprocess.run([sys.executable,'-Bu',str(script),*args],check=True,stdout=f,stderr=subprocess.STDOUT)
    (out/(stage+'.done')).touch()
if budget:
    for name in ['raw.npz','protocol.json','check.json','pruning.json']:
        if not (out/name).exists():shutil.copyfile(base/name,out/name)
else:
    for _ in range(600):
        if (out/'check.json').exists():break
        time.sleep(2)
    assert (out/'check.json').exists()
    run('fixed',pilot/'replay.py','--fixed')
run('plan',old/'plan.py','--budget-m4' if budget else '--paired')
if budget:
    a,b=[read(p/'geometry.json') for p in (base,out)]
    assert all(a[k]==b[k] for k in ['graph','hulls'])
else:
    g,c=read(out/'geometry.json'),read(out/'check.json')
    assert g['hits']==c['hits'] and g['safe']==c['safe']
run('replay',pilot/'replay.py',*(['--budget-m4'] if budget else []))
run('summary',pilot/'summary.py','--shared-memory')
