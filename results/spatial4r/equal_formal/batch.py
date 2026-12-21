import json, subprocess, sys, time, threading
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
root=Path(__file__).resolve().parent
def load(path): return json.loads(path.read_text())
def available():
    return int(Path('/proc/meminfo').read_text().split('MemAvailable:')[1].split()[0])/1048576
def monitor():
    while True:
        a=available()
        with (root/'memory.csv').open('a') as f: print(time.time(),a,sep=',',file=f)
        if a<12:
            print('Memory stop',a,flush=True)
            import os
            os._exit(75)
        time.sleep(2)
def run(i,stage,*args):
    while available()<20: time.sleep(5)
    tag=stage+str(i)+'_'.join(args)
    print(time.ctime(),tag,flush=True)
    with (root/(tag+'.log')).open('a') as f:
        subprocess.run([sys.executable,'-Bu',str(root/(stage+'.py')),*(['reserve'] if stage=='probe' else []),str(i),*args],stdout=f,stderr=subprocess.STDOUT,check=True)
def offline(i):
    try:
        for stage,path in [('base',f'{i}/coverage.json'),('grow',f'expanded/{i}/coverage.json'),('probe',f'reserve{i}.json')]:
            if not (root/path).exists(): run(i,stage)
        return load(root/f'reserve{i}.json')['eligible']
    except Exception as e:
        print('Offline error',i,repr(e))
        return None
threading.Thread(target=monitor,daemon=True).start()
eligible=[]
with ThreadPoolExecutor(4) as pool:
    for start in range(0,60,4):
        ids=list(range(start,start+4))
        flags=list(pool.map(offline,ids))
        print('Screen',ids,flags)
        if None in flags: raise RuntimeError('Review offline errors before continuing')
        new=[i for i,flag in zip(ids,flags) if flag][:20-len(eligible)]
        eligible.extend(new)
        (root/'decision.json').write_text(json.dumps(dict(screened=start+4,eligible=eligible)))
        for i in new:
            if (root/f'result{i}.csv').exists(): continue
            list(pool.map(lambda m:run(i,'plan',m,'validated'),load(root/'protocol.json')['methods']))
            run(i,'evaluate')
        if len(eligible)==20: break
print('Finished',eligible)
