set -eu
o=$(dirname "$0")
name=$1
shift
cg="/sys/fs/cgroup$(cut -d: -f3 /proc/self/cgroup)"
test "$(cat "$cg/memory.max")" = 12884901888
test "$(awk '/MemAvailable/{print $2}' /proc/meminfo)" -gt 20971520
python -Bu -m "$@" > "$o/$name.log" 2>&1 &
worker=$!
while kill -0 "$worker" 2>/dev/null; do
  available=$(awk '/MemAvailable/{print $2}' /proc/meminfo)
  echo "$(date -Iseconds),$available,$(cat "$cg/memory.current")" >> "$o/$name.memory.csv"
  if (( available < 12582912 )); then kill -TERM "$worker" || true; break; fi
  sleep 1
done
wait "$worker"
