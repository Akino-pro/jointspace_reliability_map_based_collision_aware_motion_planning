#!/bin/bash
set -eu
out=$(dirname "$0")
python3 "$out/prepare.py"
exec systemd-run --user --pipe --wait --collect --unit=planar3r-epsilon-small --working-directory="$PWD" -p MemoryHigh=16G -p MemoryMax=20G -p MemorySwapMax=0 -p Nice=5 /bin/bash "$out/run.sh" solve
