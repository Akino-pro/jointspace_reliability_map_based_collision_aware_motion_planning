#!/bin/bash
set -eu
c=$(dirname "$0")
d="$c/../equal_pilot"
for level in 30 50 70; do
  o="$c/$level"
  [[ -f "$o/check.json" ]] || continue
  [[ ! -f "$o/summary.json" ]] || continue
  export EQUAL7R_OUTPUT="$o"
  if [[ ! -f "$o/planned" ]]; then
      bash "$d/run.sh" "$d/plan.py" --solve > "$o/solve.log" 2>&1 || { tail -8 "$o/solve.log"; continue; }
      touch "$o/planned"
  fi
  bash "$d/run.sh" "$d/replay.py" > "$o/replay.log" 2>&1
  python3 "$d/summary.py"
done
