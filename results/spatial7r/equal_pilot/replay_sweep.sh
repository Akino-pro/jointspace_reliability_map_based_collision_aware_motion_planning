#!/bin/bash
set -eu
d=$(dirname "$0")
for o in "$d"/centers_* "$d"/intersection-slp_*; do
    test -f "$o/solved" || continue
    export EQUAL7R_OUTPUT="$o"
    if [[ ! -f "$o/summary.json" ]]; then
        bash "$d/run.sh" "$d/replay.py" > "$o/replay.log" 2>&1
        python3 "$d/summary.py"
    fi
done
