"""Complete a deterministic prefix in parallel, bounded by the number of remaining slots."""
import json, os, sys, subprocess, time, threading
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor, wait, FIRST_COMPLETED
root=Path(__file__).resolve().parent
v=root.parent/'equal_independent'
d=root.parent/'equal_pilot'
limit=threading.Semaphore(3)
def scene(i):
    p=root/str(i)
    base=root/'base'/str(i)
    for q in [p,base]:q.mkdir(exist_ok=True)
    if (p/'excluded.txt').exists():return False
    if (p/'summary.json').exists():return True
    def run(name,script,out,*args):
        if (p/(name+'.done')).exists():return True
        log=p/(name+'.log')
        print(time.ctime(),i,name)
        started=time.monotonic()
        with log.open('w') as stream:
            rc=subprocess.call([sys.executable,'-Bu',str(script),*args],env=dict(os.environ,EQUAL7R_OUTPUT=str(out)),stdout=stream,stderr=subprocess.STDOUT)
        with (p/'timing.csv').open('a') as t:print(name,time.monotonic()-started,rc,sep=',',file=t)
        if rc:
            msg=log.read_text().strip().splitlines()[-1]
            if not (p/'screen.json').exists() and (msg in [k+' budget exceeded' for k in ['Box','Node','Edge','Target']] or any(k in msg for k in ['configuration_space_margin','A frozen SSM branch did not close','No near uncovered seed','Review intake before adding seeds','Expanded validation collision'])):
                (p/'excluded.txt').write_text(msg)
            else:raise RuntimeError((i,name,msg))
        if (base/'excluded.txt').exists():(p/'excluded.txt').write_text((base/'excluded.txt').read_text())
        if (p/'excluded.txt').exists():return False
        (p/(name+'.done')).touch()
        return True
    if not run('design',root/'design.py',base,str(i)):return False
    if not run('build',v/'build.py',base):return False
    if not run('grow',root/'grow.py',p):return False
    with limit:
        if not run('plan',v/'plan.py',p):return False
    run('replay',d/'replay.py',p)
    run('summary',d/'summary.py',p,'--shared-memory')
    return True
active={}
n=i=0
with ThreadPoolExecutor(max_workers=16) as pool:
    while n<20:
        while i<100 and n+len(active)<20:
            active[pool.submit(scene,i)]=i
            i+=1
        if not active:break
        for fut in wait(active,return_when=FIRST_COMPLETED).done:
            idx=active.pop(fut)
            ok=fut.result()
            n+=int(ok)
            print(time.ctime(),idx,'complete' if ok else 'excluded',n)
print('Finished',n)
