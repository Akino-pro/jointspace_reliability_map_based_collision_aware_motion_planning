set -eo pipefail
source ~/.venvs/planar3r-drake/activate-planar3r.sh
out=$(dirname "$0")
exec 9>"$out/run.lock"
flock -n 9 || exit 2
trap 'echo $? > "$out/run.exit_code.txt"' EXIT
sha256sum --quiet -c docs/PLANAR3R_FROZEN_INPUTS.sha256
python -Bu - "$out" <<'PY'
from pathlib import Path
import subprocess,sys,time,datetime,json
out=Path(sys.argv[1])
cfg=json.loads((out/'protocol.json').read_text())
cg=Path('/sys/fs/cgroup')/Path('/proc/self/cgroup').read_text().strip().split('::')[1].lstrip('/')
assert int((cg/'memory.max').read_text())==38*2**30
pending=[0,1,4,3,2,5]
running={}
fail=[]
with (out/'memory.csv').open('a',buffering=1) as log:
    if not log.tell(): print('time,available_gib,service_gib,jobs',file=log)
    while pending or running:
        for i,p in list(running.items()):
            if p.poll() is not None:
                if p.returncode: fail.append(i)
                print('exit',i,p.returncode,flush=True)
                del running[i]
        a=int(Path('/proc/meminfo').read_text().split('MemAvailable:')[1].split()[0])/1048576
        used=int((cg/'memory.current').read_text())/2**30
        print(f'{datetime.datetime.now().astimezone().isoformat()},{a:.3f},{used:.3f},{len(running)}',file=log)
        if running and (a<10 or used>35):
            i=next(reversed(running))
            running[i].terminate()
            print('Memory reserve reached',i,flush=True)
        elif pending and (not running or (len(running)<2 and pending[0] not in (2,5))) and a>23 and used<20:
            i=pending.pop(0)
            with (out/cfg['scenes'][i]['scene']/'run.log').open('a') as f:
                running[i]=subprocess.Popen([sys.executable,'-Bu','-m','scripts.planar3R_ablation',
                                             str(out),'run','--index',str(i)],stdout=f,stderr=subprocess.STDOUT)
            print('start',i,flush=True)
        time.sleep(1)
print((cg/'memory.events').read_text())
sys.exit(bool(fail))
PY
