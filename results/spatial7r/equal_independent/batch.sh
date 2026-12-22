#!/bin/bash
set -eu
v=$(dirname "$0")
d="$v/../equal_pilot"
run_stage(){
    echo "$(date -Iseconds) scene $i $1"
    if ! bash "$d/run.sh" "$2" "${@:3}" > "$o/$1.log" 2>&1; then
        tail -10 "$o/$1.log"
        if [[ ! -e "$o/screen.json" ]] && grep -Eq '^((Box|Edge|Node|Target) budget exceeded|RuntimeError: (The current center of the IRIS region is within options.configuration_space_margin|A frozen SSM branch did not close))' "$o/$1.log"; then
            grep -E 'budget exceeded|^RuntimeError:' "$o/$1.log" > "$o/excluded.txt"
        else
            exit 1
        fi
    fi
}
n=0
for i in {0..14}; do
    o="$v/$i"
    mkdir -p "$o"
    export EQUAL7R_OUTPUT="$o"
    if [[ ! -e "$o/excluded.txt" && ! -f "$o/protocol.json" ]]; then run_stage design "$v/design.py" "$i"; fi
    if [[ ! -e "$o/excluded.txt" && ! -f "$o/check.json" ]]; then run_stage build "$v/build.py"; fi
    if [[ ! -e "$o/excluded.txt" && ! -f "$o/planned" ]]; then
        run_stage plan "$v/plan.py"
        if [[ ! -e "$o/excluded.txt" ]]; then touch "$o/planned"; fi
    fi
    if [[ -e "$o/excluded.txt" ]]; then echo "Excluded $i $(cat "$o/excluded.txt")"; continue; fi
    if [[ ! -s "$o/summary.json" ]]; then
        run_stage replay "$d/replay.py"
        python3 "$d/summary.py"
    fi
    echo "Complete $i"
    n=$((n+1))
    if [[ $n -eq 5 ]]; then break; fi
done
echo "Finished $n"
