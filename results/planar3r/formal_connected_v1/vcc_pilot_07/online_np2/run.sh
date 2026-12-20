set -eo pipefail
source ~/.venvs/planar3r-drake/activate-planar3r.sh
out=results/planar3r/formal_connected_v1/vcc_pilot_07/online_np2
exec 9>"$out/run.lock"
flock -n 9 || exit 2
exec >>"$out/run.log" 2>&1
trap 'echo $? > "$out/exit_code.txt"; date -Is >> "$out/machine.txt"' EXIT
sha256sum --quiet -c docs/PLANAR3R_FROZEN_INPUTS.sha256
{ date -Is; git rev-parse HEAD; python -V; lscpu | head -16; free -h; env | grep -E '^(PLANAR3R_MOSEK_THREADS|OPENBLAS_NUM_THREADS|MALLOC_ARENA_MAX|MPLBACKEND)='; echo 'Native Linux. MemoryHigh=20G MemoryMax=24G MemorySwapMax=0 Nice=5'; } >> "$out/machine.txt"
uv pip freeze > "$out/requirements.txt"
python -B -u - "$out" <<'PY'
from pathlib import Path
import subprocess,sys,time,datetime,json,hashlib
out=Path(sys.argv[1])
cg=Path('/sys/fs/cgroup')/Path('/proc/self/cgroup').read_text().strip().split('::')[1].lstrip('/')
def available():
    return int(Path('/proc/meminfo').read_text().split('MemAvailable:')[1].split()[0])/1048576
cmd=[sys.executable,'-B','-u','-m','scripts.planar3R_equal_failure_benchmark','--source','results/planar3r/obstacle_benchmark_gap1e4_lock10','--checkpoints','results/planar3r/formal_connected_v1/vcc_pilot_07/np2','--scenes','circle_direct_01','rectangle_passage_01','--output',str(out),'--connectivity-map','--require-goal-sample','--fallback-seconds','0.5']
for scene in ("circle_direct_01","rectangle_passage_01"):
    audit=json.loads((out.parent/"audit"/(scene+"_np2.json")).read_text())
    assert audit["metrics"]["screen_pass"] and audit["metrics"]["edges"] <= 2000
    assert audit["checkpoint_sha256"]==hashlib.sha256((out.parent/"np2"/(scene+".npz")).read_bytes()).hexdigest()
print(datetime.datetime.now().astimezone(),cmd)
assert int((cg/'memory.max').read_text())==24*2**30
with (out/'memory.csv').open('a',buffering=1) as log:
    if not log.tell(): print('time,available_gib,service_gib',file=log)
    while available()<26: time.sleep(10)
    proc=subprocess.Popen(cmd)
    while proc.poll() is None:
        a=available()
        used=int((cg/'memory.current').read_text())/2**30
        print(f'{datetime.datetime.now().astimezone().isoformat()},{a:.3f},{used:.3f}',file=log)
        if a<12:
            print('Memory reserve reached, stopping benchmark',a)
            proc.terminate()
            try: proc.wait(timeout=5)
            except subprocess.TimeoutExpired: proc.kill(); proc.wait()
            sys.exit(75)
        time.sleep(1)
    print((cg/'memory.events').read_text())
    sys.exit(proc.returncode)
PY
python -B -m scripts.summarize_planar3R_obstacle_benchmark "$out" --write-csv | tee "$out/summary.txt"
cp "$out/summary.csv" "$out/obstacle_summary.csv"
python -B -m scripts.summarize_planar3R_connected "$out" | tee "$out/connected_summary.txt"
python -B -m scripts.planar3R_saved_path_audit "$out" "$out/paths.csv"
