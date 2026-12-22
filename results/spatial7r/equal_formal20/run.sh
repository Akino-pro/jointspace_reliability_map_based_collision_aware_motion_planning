#!/bin/bash
set -eu
d=$(dirname "$0")
if [[ "$1" != guarded ]]; then
  exec systemd-run --user --pipe --wait --collect --unit=equal7r-formal20 --working-directory="$PWD" -p MemoryHigh=6G -p MemoryMax=8G -p MemorySwapMax=0 -p CPUQuota=1600% -p Nice=5 --setenv="EQUAL7R_OUTPUT=${EQUAL7R_OUTPUT:-$d}" bash "$0" guarded "$@"
fi
shift
source ~/.venvs/planar3r-drake/activate-planar3r.sh
export PYTHONPATH="$PWD" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PLANAR3R_MOSEK_THREADS=1
cg="/sys/fs/cgroup$(cut -d: -f3 /proc/self/cgroup)"
test "$(cat "$cg/memory.max")" = 8589934592
test "$(cat "$cg/memory.swap.max")" = 0
avail(){ awk '/MemAvailable/{print $2}' /proc/meminfo; }
test "$(avail)" -gt 25165824
python -Bu "$@" &
pid=$!
while kill -0 "$pid" 2>/dev/null; do
  a=$(avail)
  echo "$(date -Iseconds),$a,$(cat "$cg/memory.current")" >> "$EQUAL7R_OUTPUT/memory.csv"
  if (( a < 16777216 )); then kill -TERM "$pid" || true; break; fi
  sleep 1
done
wait "$pid"
