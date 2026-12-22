#!/bin/bash
set -eu
c=$(dirname "$0")
d="$c/../equal_pilot"
for level in 50 70; do
  o="$c/tight/$level"
  mkdir -p "$o"
  if [[ ! -e "$o/nominal.json" ]]; then
    cp "$c/$level"/{raw.npz,check.json,protocol.json,pruning.json} "$o/"
    EQUAL7R_OUTPUT="$o" bash "$d/run.sh" "$c/tight.py" --solve > "$o/solve.log" 2>&1
  fi
  python3 "$c/combine.py" "$level"
  export EQUAL7R_OUTPUT="$c/fallback/$level"
  bash "$d/run.sh" "$d/replay.py" > "$EQUAL7R_OUTPUT/replay.log" 2>&1
  python3 "$d/summary.py"
done
