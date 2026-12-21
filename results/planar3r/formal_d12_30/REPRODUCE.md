# Reproducing the 30-task run

Use the repository root and the licensed Drake environment on this workstation.
For a fresh run choose an unused output directory. Keep this archive intact.
The launcher requires a Linux user systemd session and samples memory every
0.5 s. It stops launching at 20 GiB available and terminates a worker below
12 GiB. Rerun an interrupted phase after checking its logs. The launcher
uses eight workers for preparation and independent checks and five workers
for planning. Per-slot logs and phase exit codes go under the output directory.

```bash
set -e
source ~/.venvs/planar3r-drake/activate-planar3r.sh
archive=results/planar3r/formal_d12_30
out=results/planar3r/formal_d12_30_repeat
mkdir "$out"
cp "$archive"/{run.sh,verify_grid_misses.py,plot.py} "$out/"
phase_run() {
  systemd-run --user --pipe --wait --collect --working-directory="$PWD" \
    -p MemoryHigh=24G -p MemoryMax=30G -p MemorySwapMax=0 -p Nice=5 \
    /bin/bash "$out/run.sh" "$1"
}
python -B -m scripts.planar3R_formal "$out" intake
phase_run prepare
python -B -m scripts.planar3R_formal "$out" freeze
phase_run offline
python -B -m scripts.summarize_planar3R_formal "$out" offline
PYTHONPATH=. python -B "$out/verify_grid_misses.py"
phase_run solve
python -B -m scripts.summarize_planar3R_formal "$out" online
phase_run sweep
python -B -m scripts.summarize_planar3R_formal "$out" sweep
python -B "$out/plot.py"
```

For checking the stored artifacts, use only the three summarizer commands
with the archive as the output directory. They rewrite derived CSV and JSON
summaries and validate hashes and successful paths. The sequential example
avoids worker contention. The recorded offline independent audit overlapped
the beginning of the main solve. An exact timing match is unlikely.

The four archived solver diagnostics can be run separately with
`PYTHONPATH=. python -B "$archive/verify_solver.py" INDEX` for indices
0, 1, 3 and 4. This overwrites diagnostic outputs. The formal comparison
does not use these results for scoring.
