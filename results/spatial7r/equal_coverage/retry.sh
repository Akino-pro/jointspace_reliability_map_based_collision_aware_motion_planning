#!/bin/bash
set -eu
c=$(dirname "$0")
d="$c/../equal_pilot"
for level in "$@"; do
    src="$c/$level"
    if [[ $level == control ]]; then src="$c/../equal_refined/expanded"; fi
    o="$c/tight/$level"
    mkdir -p "$o"
    export EQUAL7R_OUTPUT="$o"
    if [[ ! -e "$o/planned" ]]; then
        cp "$src"/{raw.npz,check.json,protocol.json,pruning.json} "$o/"
        bash "$d/run.sh" "$c/tight.py" --solve > "$o/solve.log" 2>&1
        grep -E 'success |failed ' "$o/solve.log"
        python3 - "$o" "$src" <<'PY'
import sys,json
from pathlib import Path
p,q=map(Path,sys.argv[1:])
a,b=[json.loads((r/'geometry.json').read_text()) for r in (p,q)]
assert all(a[k]==b[k] for k in ['graph','hulls','input_graph','input_hulls'])
assert all(m['success'] for m in json.loads((p/'nominal.json').read_text())['methods'].values())
PY
        touch "$o/planned"
    fi
    if [[ ! -e "$o/summary.json" ]]; then
        bash "$d/run.sh" "$d/replay.py" > "$o/replay.log" 2>&1
        python3 "$d/summary.py"
    fi
done
