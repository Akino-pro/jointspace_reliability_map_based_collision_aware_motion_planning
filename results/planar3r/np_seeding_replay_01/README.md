# Fixed-path IRIS-NP recovery replay, 20 December 2026

**Changing the recovery cover left every final outcome unchanged.** All four
covers recovered the same 470 of 720 states. D24 converted 131 grid rescues
into slice successes, including 78 on J3, 44 on J2 and 9 on J1. Grid calls
fell by 51.6%, while mean online time increased by a factor of 9.3.

| Cover | Slice successes | Grid calls | Grid rescues | Final | Mean ms | Median ms | P95 ms |
|---|---:|---:|---:|---:|---:|---:|---:|
| A | 282 | 254 | 188 | 470 | 26.8 | 19.0 | 94.2 |
| D12 | 385 | 151 | 85 | 470 | 91.9 | 93.9 | 195.3 |
| D16 | 394 | 142 | 76 | 470 | 144.1 | 160.4 | 305.7 |
| D24 | 413 | 123 | 57 | 470 | 249.0 | 244.1 | 628.4 |

Among the 282 locks that called GCS for every cover, the mean number of
directed slice edges increased from 3.54 to 110.50 and mean pre-fallback time
from 18.6 to 339.7 ms. Pre-fallback includes loading the checkpoint, IK,
slicing, building the graph, solving and path checks. The solver alone was
not timed. Across all 720 states, mean grid time including zeros dropped
from 15.5 to 7.4 ms. Stage timings are measured under parallel load.

Of 250 failures, 160 had no IK, 24 had only colliding IK, and the remaining
66 had no path found by the slice or the tested grids. Failure of the grids
does not prove infeasibility. No timeout, solver error or path validation
failure occurred. The original cover reproduced the archived statuses exactly.

The four nominal objectives were unchanged. On the connected planner's own
180 locks the slice count rose from 101 to 113 while the total stayed at
120. A different cover during nominal optimization could change those paths
and is outside this experiment. Use A for the current latency-sensitive
baseline. If avoiding grid calls matters, test pruning redundant 2D regions
and edges on D12 before scaling nominal graphs.

## Protocol and checks

Use the 24 successful paths from [the four-method pilot](../ablation_3r_01/README.md).
For each path verify the three joints and ten arc fractions per joint and
repeat the exact same failure state with the original base and the
[filtered D12, D16 and D24 checkpoints](../np_seeding_01/README.md).
D24 denotes the budget, with 22–24 retained regions. Parent prefix, model,
checkpoint hashes, goal and safe locked IK are checked. The order rotates
over four balanced sequences, with each cover first 180 times. A is also
solved fresh. Grid fallback uses 121 and 301 cells per axis under one 0.5 s
budget per eligible call. This budget does not limit slice time. MOSEK uses
two threads per solve. Each of 1,880 successful recovery paths passed the
independent segment, fixed-joint, start and goal checks.

[Summary](summary.csv) · [720 paired states](paired.csv) · [Transitions](transitions.csv)
· [By method](method.csv) · [By joint](joint.csv) · [By scene](scene.csv)
· [Verification](verification.json) · [Protocol](protocol.json)

Two concurrent scene workers took 204 seconds, sampled service peak 2.38 GiB
and minimum available host memory 42.66 GiB. The service recorded zero OOM
events. Tests and offline checks are separate from the timed trials.

## Reproduce from the repository root

Use a fresh output directory. The run phase resumes at completed path files.

```bash
set -eo pipefail
source ~/.venvs/planar3r-drake/activate-planar3r.sh
o=results/planar3r/np_seeding_replay_repro
python -B -m scripts.planar3R_np_seeding_replay "$o" prepare
cp results/planar3r/np_seeding_replay_01/run.sh "$o/"
systemd-run --user --pipe --wait --collect --working-directory="$PWD" \
  -p MemoryHigh=24G -p MemoryMax=30G -p MemorySwapMax=0 -p Nice=5 /bin/bash "$o/run.sh" run
python -B -m scripts.summarize_planar3R_np_seeding_replay "$o"
```
