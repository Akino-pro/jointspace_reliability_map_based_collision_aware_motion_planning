# Optimized recovery replay

All 2,880 trials repeated the [previous replay](../np_seeding_replay_01/README.md)
using the same nominal paths, covers, IK, lock order, grid budget and
two-worker scheduler. This run enabled nonperiodic 2D slice pruning.
Every slice and final success flag remained unchanged. All 1,880 successful
paths passed independent validation. No successful path grew by more than
1e-5 rad. Timing compares separate runs under parallel load.

| Cover | Mean before / after (ms) | P95 before / after (ms) | Direct paths | GCS calls after |
|---|---:|---:|---:|---:|
| A | 26.8 / 21.4 | 94.2 / 90.0 | 230 | 52 |
| D12 | 91.9 / 28.6 | 195.3 / 95.7 | 279 | 106 |
| D16 | 144.1 / 40.5 | 305.7 / 187.7 | 288 | 106 |
| D24 | 249.0 / 64.7 | 628.4 / 301.7 | 299 | 114 |

For the closest safe IK, a straight line must lie within the slice union
and pass a conservative independent segment check. Otherwise remove contained
polygons. An overlap edge can be removed if a third polygon contains the
intersection and its two replacement edges are retained. Protection against
further removal preserves the replacement. These rules assume bounded 2D
slices in one nonperiodic chart. The original behavior is the default.
See [paired comparison](comparison.csv) and [summary](summary.csv).

Run from the project root in a new folder.

```bash
source ~/.venvs/planar3r-drake/activate-planar3r.sh
o=results/planar3r/np_seeding_replay_02_repro
python -B -m scripts.planar3R_np_seeding_replay "$o" prepare --optimize-slice
cp results/planar3r/np_seeding_replay_02/run.sh "$o/"
systemd-run --user --pipe --wait --collect --working-directory="$PWD" \
  -p MemoryHigh=24G -p MemoryMax=30G -p MemorySwapMax=0 -p Nice=5 /bin/bash "$o/run.sh" run
python -B -m scripts.summarize_planar3R_np_seeding_replay "$o"
python -B -m scripts.compare_planar3R_slice_replays results/planar3r/np_seeding_replay_01 "$o"
```
