#!/bin/bash
set -eu
b=$(dirname "$0")
d="$b/../equal_pilot"
export EQUAL7R_OUTPUT="$b/fixed"
o=$EQUAL7R_OUTPUT
mkdir -p "$o"
if [[ ! -f "$o/nominal.json" ]]; then
  cp "$b/expanded"/{raw.npz,check.json,protocol.json} "$o/"
  cp "$b/fine"/{geometry.json,nominal.json} "$o/"
fi
bash "$d/run.sh" "$d/replay.py" > "$o/replay.log" 2>&1
python3 "$d/summary.py"
