#!/bin/bash
set -eu
b=$(dirname "$0")
d="$b/../equal_pilot"
export EQUAL7R_OUTPUT="$b/$1"
o="$EQUAL7R_OUTPUT"
if [[ ! -f "$o/nominal.json" ]]; then
    bash "$d/run.sh" "$d/plan.py" --solve > "$o/solve.log" 2>&1
fi
bash "$d/run.sh" "$d/replay.py" > "$o/replay.log" 2>&1
python3 "$d/summary.py"
