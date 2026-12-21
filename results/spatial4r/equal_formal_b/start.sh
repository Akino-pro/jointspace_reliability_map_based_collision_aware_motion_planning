#!/bin/bash
set -eu
d=$(dirname "$0")
systemd-run --user --unit=spatial4r-formal-b --collect --working-directory="$PWD" -p MemoryHigh=10G -p MemoryMax=14G -p MemorySwapMax=0 -p Nice=5 -p CPUQuota=800% /bin/bash -c 'source ~/.venvs/planar3r-drake/activate-planar3r.sh; export PYTHONPATH="$PWD" OMP_NUM_THREADS=1; exec python -Bu "$1/batch.py" >>"$1/batch.log" 2>&1' _ "$d"
