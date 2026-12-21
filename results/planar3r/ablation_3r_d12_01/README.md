# Filtered D12 four-method pilot, 20 December 2026

All 24 nominal plans passed. Each used 30 locks. The six scenes repeat the
[previous pilot](../ablation_3r_01/README.md) with identical obstacles, robot,
start, goal, graph rules and candidate budgets. All methods within each
scene shared geometry and target hashes. Both nominal and recovery planning
use [filtered D12](../np_seeding_01/README.md), with [optimized recovery](../np_seeding_replay_02/README.md).
Results are descriptive. Locks on one path are correlated, and the six
scenes use only one start and goal. No new target generalization was tested.

| Method | Slice /180 | Grid calls | Total /180 | Mean length (rad) | Recovery P95 (ms) |
|---|---:|---:|---:|---:|---:|
| M1 length | 78 | 41 | 101 | 5.65 | 129.5 |
| M2 kinematic | 67 | 71 | 106 | 6.34 | 118.2 |
| M3 collision | 80 | 58 | 111 | 7.07 | 117.5 |
| M4 connected | 115 | 24 | 129 | 8.12 | 107.7 |

M4 exceeded M3 in four scenes, tied on circle passage and lost on rectangle
direct. Its mean path was 14.9% longer. The first five scenes, excluding
rectangle passage, scored 84, 89, 96 and 108 of 150. The full six-scene
cohort remains primary. The previous cover scored 103, 118, 129 and 120 of
180. Rerunning only recovery on those old paths changed no final outcome.
Replanning changed graph size, routes and lock states. The difference cannot
be attributed solely to the map scores. M1 is a length objective with
approximate rounding. Other methods found shorter paths on circle offset
and rectangle direct.

## Time per query

Seconds per M4 plan from total_seconds minus geometry_seconds. The setup column
uses the uncached first method. It includes task-dependent map and graph work
and excludes offline generation of the IRIS parents. Recovery is separate.

| Scene | Nodes | Directed edges | Setup (s) | M4 query (s) |
|---|---:|---:|---:|---:|
| Circle direct | 489 | 4202 | 13.53 | 134.66 |
| Circle offset | 467 | 3176 | 11.26 | 123.34 |
| Circle passage | 1278 | 8418 | 28.98 | 551.43 |
| Rectangle direct | 465 | 3376 | 15.00 | 97.18 |
| Rectangle offset | 576 | 4278 | 17.50 | 169.57 |
| Rectangle passage | 2522 | 15006 | 56.47 | 1844.62 |

Mean 486.8 s, median 152.1 s. The four direct and offset cases averaged
131.2 s. The first five averaged 215.2 s. The rectangle passage alone
took 48.5, 35.0, 48.4 and 30.7 minutes for M1 to M4. Both passages ran alone.
Other scenes ran up to two at a time. Total wall time was 3 h 42 min 26 s,
sampled peak service memory 30.54 GiB and minimum host available 15.92 GiB.
No OOM or grid timeout. Keep oversize graphs separate in future comparisons.

[Scenes](scenes.csv) · [Joint counts](joints.csv) · [Summary](summary.json)
· [Protocol](protocol.json) · [Memory](memory.csv)

## Reproduce in a fresh directory from the repository root

```bash
source ~/.venvs/planar3r-drake/activate-planar3r.sh
o=results/planar3r/ablation_3r_d12_repro
python -B -m scripts.planar3R_ablation "$o" prepare --d12 results/planar3r/np_seeding_01
cp results/planar3r/ablation_3r_d12_01/run.sh "$o/"
systemd-run --user --pipe --wait --collect --working-directory="$PWD" \
  -p MemoryHigh=32G -p MemoryMax=38G -p MemorySwapMax=0 -p Nice=5 /bin/bash "$o/run.sh"
python -B -m scripts.summarize_planar3R_holdout "$o"
```
