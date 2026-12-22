"""Run independent scenes concurrently within one guarded unit."""
import subprocess, os, sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
root=Path(__file__).resolve().parent
def stage(i):
    out=root/i
    out.mkdir(exist_ok=True)
    with (out/(sys.argv[1]+'.worker.log')).open('a') as f:
        code=subprocess.call([sys.executable,'-Bu',str(root/(sys.argv[1]+'.py'))],
            env=dict(os.environ,EQUAL7R_OUTPUT=str(out)),stdout=f,stderr=subprocess.STDOUT)
    print(i,code,flush=True)
    return code
with ThreadPoolExecutor(max_workers=5) as pool:
    results=list(pool.map(stage,sys.argv[2:]))
sys.exit(int(any(results)))
