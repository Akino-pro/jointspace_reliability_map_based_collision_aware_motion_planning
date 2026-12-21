set -eu
d=$(dirname "$0")
systemd-run --user --pipe --wait --collect --working-directory="$PWD" -p MemoryHigh=8G -p MemoryMax=12G -p MemorySwapMax=0 -p Nice=5 /bin/bash -c 'source ~/.venvs/planar3r-drake/activate-planar3r.sh; export PYTHONPATH="$PWD"; bash "$@"' _ "$d/run_file.sh" "$@"
