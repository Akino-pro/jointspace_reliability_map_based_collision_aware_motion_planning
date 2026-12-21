# Four objectives on one graph per scene

This pilot reuses the six scenes and start-preserving IRIS-NP covers from
[the earlier run](../heldout_3r_01_start/README.md). All six were known before
this pilot. Do not pool observations with earlier runs. The pilot uses no
extra recovery bridge. The complete scene list and budgets are in [protocol.json](protocol.json).

## Outcomes

All 24 nominal paths and 720 lock records passed the archive checks.
See [scene rows](scenes.csv), [joint breakdown](joints.csv) and [summary](summary.json).

| Method | Slice /180 | Grid calls | Grid rescues | Final /180 | Mean length (rad) | Online p95 (ms) |
|---|---:|---:|---:|---:|---:|---:|
| M1 length | 54 | 62 | 49 | 103 | 5.737 | 88.2 |
| M2 kinematic | 55 | 88 | 63 | 118 | 7.699 | 138.3 |
| M3 collision | 72 | 78 | 57 | 129 | 6.634 | 132.0 |
| M4 connected | 101 | 26 | 19 | 120 | 6.784 | 76.4 |

M4 gained 29 slice recoveries over M3 and received 38 fewer grid rescues.
It led M3 in final recovery on the two direct tasks and trailed on both offsets
and passages. On circle passage, M4 lost two J1 and six J2 successes relative
to M3. Seven extra locks had no IK and one had only colliding IK. Both
recovered every J3 lock. Rectangle passage M1 returned 7.709 rad while M4
found 6.358 rad. Check route rounding and target selection before scaling.
Never interpret M1 as a lower bound. Shorter routes found by other objectives
indicate a solver-quality limitation.

The two-worker service completed in 15 min 31 s, with sampled peak 17.98 GiB
and minimum host available 27.60 GiB. No service OOM or grid timeout.
The 76 tests in tests.log passed.

## Comparison

M1 assigns unit length cost throughout. For M2–M4 the weight is 0.01 + 1 − R.
R uses the existing conditional reliability lookup (0, 0.6, 0.8, 1 for zero
through three recoverable joints). It is not an empirical success probability.

* M2 projects the complete ordered target self-motion branches onto each joint.
* M3 projects contiguous collision-free runs of those same samples without
  requiring IRIS membership. Gaps and chart jumps break runs.
* M4 propagates safe target intervals through IRIS overlaps at the fixed
  joint angle. The inherited interval clipping approximates the sampled curve.

All four use the same IRIS parents, start, task, common subdivision at the union
of all interval boundaries, graph, sampled target hulls and candidate budgets.
Exact duplicate cells with the same scores retain all parent memberships.
Inside a parent we connect feasible face neighbors of the boxes. Across
parents we require positive-volume intersection. This sparse graph excludes
edge and corner shortcuts present in the previous full adjacency graph.
It changes candidate routes, so prior three-method scores are not a control.
Geometry and target hashes exclude the varying objective. M1 pays shared
geometry setup once. Stage times exclude setup and include concurrent load.
Each stage uses at most 100 rounded paths and 150 trials. Relaxation and
rounding do not certify a globally shortest path. Every successful path is
checked independently. Ten arc fractions per joint give 30 locks per plan,
with a 0.5 s budget per eligible fallback. Fractions match across objectives
but joint configurations can differ. The independent units are the six scenes.

## Independent offline check

[Results by joint](independent_summary.json) use key 0 for the aggregate.
For each scene, sample 32 uniform and 32 start-to-safe-goal interpolated
configurations, retaining only collision-free starts inside the base cover.
Test every joint at each configuration. These samples do not depend on the
planned trajectories. Seed is 842501 plus scene seed. Solve locked IK and
filter collisions, then search a conservative 301 × 301 grid and retry misses
at 501 × 501 whenever a safe goal exists. No periodic seams. Grid success
provides a path witness. A grid miss alone does not establish infeasibility.
M1 has no recovery prediction. Each independent.json stores the configurations,
safe IK, predictions, grid outcomes and map construction time (all three
interval maps together, excluding IRIS, common partition and GCS).

| Map | Accuracy | Precision | Recall | F1 |
|---|---:|---:|---:|---:|
| M2 | 88.89% | 81.20% | 100% | 89.63% |
| M3 | 90.02% | 82.78% | 100% | 90.58% |
| M4 | 81.42% | 100% | 61.30% | 76.01% |

Each map agreed on 1,152/1,152 with its own reference (IK, safe IK, or
locked reachability on the original parents). M4 missed 214 of 553 grid
witnesses. Of these, 52 had no covered safe goal and 162 had disconnected
covered endpoints. J3 accounted for 145 misses, J2 for 59 and J1 for 10.

## Reproduction

Run from repository root. The wrapper schedules up to two scene processes,
logs available and service memory every second, and terminates the newest
worker if available memory falls below 10 GiB or service use exceeds 35 GiB.
The separate independent audit used a 2 GiB limit. For a fresh run use a new
directory and copy run.sh into it. Completed scenes can be resumed by
skipping prepare. The original covers must remain available for prepare.

```bash
source ~/.venvs/planar3r-drake/activate-planar3r.sh
o=results/planar3r/ablation_3r_repro
mkdir -p "$o"
cp results/planar3r/ablation_3r_01/run.sh "$o/"
python -B -m scripts.planar3R_ablation "$o" prepare
systemd-run --user --pipe --wait --collect --working-directory="$PWD" \
  -p MemoryHigh=32G -p MemoryMax=38G -p MemorySwapMax=0 -p Nice=5 /bin/bash "$o/run.sh"
python -B -m scripts.planar3R_ablation_audit "$o"
python -B -m scripts.summarize_planar3R_holdout "$o"
```
