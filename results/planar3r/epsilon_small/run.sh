set -eo pipefail
source ~/.venvs/planar3r-drake/activate-planar3r.sh
out=$(dirname "$0")
phase=${1:?phase}
exec 9>"$out/$phase.lock"
flock -n 9 || exit 2
trap 'echo $? > "$out/$phase.exit_code.txt"' EXIT
python -Bu - "$out" "$phase" <<'PY'
import sys,subprocess,time,datetime,json
from pathlib import Path
out,phase = Path(sys.argv[1]),sys.argv[2]
cg = Path('/sys/fs/cgroup')/Path('/proc/self/cgroup').read_text().strip().split('::')[1].lstrip('/')
assert int((cg/'memory.max').read_text())==20*2**30
waiting = list(range(30))
active = {}
errors = []
with (out/(phase+'_memory.csv')).open('a',buffering=1) as log:
    if not log.tell(): print('time,available_gib,service_gib,jobs',file=log)
    while active or waiting:
        for i,p in list(active.items()):
            if p.poll() is not None:
                print('exit',i,p.returncode)
                if p.returncode: errors.append(i)
                del active[i]
        a=int(Path('/proc/meminfo').read_text().split('MemAvailable:')[1].split()[0])/1048576
        used=int((cg/'memory.current').read_text())/2**30
        print(f'{datetime.datetime.now().astimezone().isoformat()},{a:.3f},{used:.3f},{len(active)}',file=log)
        if active and (a<16 or used>17):
            active[next(reversed(active))].terminate()
        elif waiting and len(active)<10 and a>24 and used<13:
            i=waiting.pop(0)
            with (out/f'{phase}_{i}.log').open('a') as f:
                active[i]=subprocess.Popen([sys.executable,'-Bu','-m','scripts.planar3R_formal',str(out),phase,str(i)],stdout=f,stderr=subprocess.STDOUT)
        time.sleep(.5)
print((cg/'memory.events').read_text())
sys.exit(bool(errors))
PY
