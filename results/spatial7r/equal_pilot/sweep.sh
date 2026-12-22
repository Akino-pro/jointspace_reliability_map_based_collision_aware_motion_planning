#!/bin/bash
set -eu
d=$(dirname "$0")
for spec in centers_1.2_100 centers_1.1_100 centers_1.5_100 centers_1.2_300 intersection-slp_1.2_100; do
    IFS=_ read -r method alpha trials <<< "$spec"
    export EQUAL7R_OUTPUT="$d/$spec"
    o=$EQUAL7R_OUTPUT
    mkdir -p "$o"
    if [[ ! -f "$o/pruning.json" ]]; then
        cp "$d"/{raw.npz,protocol.json,check.json} "$o/"
        printf '{"method":"%s","alpha":%s,"trials":%s,"seed":0}\n' "$method" "$alpha" "$trials" > "$o/pruning.json"
    fi
    if [[ ! -f "$o/solved" ]]; then
        bash "$d/run.sh" "$d/plan.py" --solve > "$o/solve.log" 2>&1
        touch "$o/solved"
    fi
done
