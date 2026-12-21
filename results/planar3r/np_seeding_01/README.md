# IRIS-NP seed policy pilot, 20 December 2026

Six existing scenes, offline only. No GCS solve or online recovery benchmark.
The strongest repeat recall was 510/573 (89.0%) after safety filtering at
cap 24, compared with 342/573 (59.7%) on the original covers. At cap 12 the
same policy reached 482/573 (84.1%) with far fewer edges. The largest common
graph at cap 24 grew to 38,524 directed edges. Test the larger cover for
recovery first, keeping the nominal graph fixed.

## Primary scan

[Summary](summary.csv) and [scene rows](scenes.csv) include rejected covers for
diagnosis. A failed collision screen rules out using that cover for planning.
Recall pools grid witnesses. Coverage and times are unweighted scene means.
The fixed baseline exhausts its seed list at 4–7 regions, so its one row
(budget 0) applies to all four caps. Each following entry gives recall and
the number of scenes passing the initial collision screen out of six.

| Policy | 8 | 12 | 16 | 24 |
|---|---:|---:|---:|---:|
| A fixed | 55.4% (6) | 55.4% (6) | 55.4% (6) | 55.4% (6) |
| B free space | 65.9% (6) | 68.5% (3) | 76.6% (3) | 80.8% (3) |
| C safe goal then free space | 63.7% (6) | 70.5% (6) | 71.5% (6) | 77.7% (3) |
| D lock gaps then C | 67.2% (6) | 82.5% (6) | 84.7% (6) | 89.1% (4) |

Base parents are the audited start-preserving 0.04 rad inset checkpoints in
[heldout_3r_01_start](../heldout_3r_01_start/README.md). Each new region uses
the same inset and IRIS-NP options. B chooses the point maximizing the minimum
over parents of the largest normalized face violation, a distance lower bound,
from 32,768 uniform candidates. C prioritizes uncovered safe target SSM samples.
D first selects uncovered points on design grid paths whose lock is still
disconnected under the current parent set. Each pool uses the same distance
rule, 0.022 extra obstacle clearance and 0.055 rad exclusion around attempted
seeds. Refresh lock reachability after each addition. Retain an inset region
if it covers its selected seed or adds sampled support. After 80 attempts
circle offset D24 had 23 regions. Smaller caps use prefixes, not separate
random draws. Added time includes design path construction for D and excludes
initial IRIS, collision screening, interval construction and graph counting.
Graph counts reproduce the four-objective common partition and sparse adjacency
of the previous ablation, retaining the start component. All six original
counts match the archived planner. No conclusion about solve time follows.

## Validation and follow-up

Each draw uses 32 uniform and 32 interpolated safe configurations per scene
inside the original cover. All three joints are evaluated at each, giving
1,152 locks per draw. The conservative 301 then 501 grid supplies positive
witnesses. Failure to find a path does not prove impossibility. Each map
prediction uses the sampled and clipped SSM intervals. A second calculation
uses locked IK and parent overlap propagation. They agreed throughout this
sample. Locks within one scene are correlated. Repeat uses new states in
the same scenes, so this is not unseen-scene validation.

Before scoring, a potential cross-scene seed-stream overlap was found.
The unused_evaluation.json files and protocol_before_seed_check.json preserve
the discarded draw. Only evaluation.json with the revised seed was scored.
The final design, evaluation and repeat draws each contain 384 distinct
configurations with no pairwise overlap. The original global screen uses
500,000 samples per scene plus 1,000 interior samples per region and vertices.

After the primary scan, the D prefixes received an additional independent
screen using 2 million uniform samples and 5,000 per region plus vertices.
Three additions were removed without replacement based only on collision
witnesses, zero-based indices 18 and 19 in circle direct and 19 in rectangle
direct. No original parent was removed. A second draw at the same increased
density passed all 18 filtered checkpoints. This is empirical screening,
not a continuous safety certificate. Only use filtered files for follow-up.
The extra_seconds column retains pre-filter generation time.

[Filtered pilot](filtered_summary.csv) · [Filtered scenes](filtered_scenes.csv)
· [New lock draw](repeat_summary.csv), with joint 0 for pooled results.

| Cover | Mean free coverage | First recall | Repeat recall | Repeat J3 recall | Mean edges | Max edges |
|---|---:|---:|---:|---:|---:|---:|
| A | 85.1% | 301/543 | 342/573 | 114/259 | 1,774 | 5,022 |
| D12 | 89.7% | 448/543 | 482/573 | 217/259 | 6,409 | 15,006 |
| D16 | 91.6% | 460/543 | 493/573 | 220/259 | 8,594 | 18,668 |
| D24 (22–24 retained) | 92.9% | 484/543 | 510/573 | 231/259 | 14,622 | 38,524 |

Repeat precision was 100% for all four. On the first draw D24 reduced
uncovered-goal misses from 80 to 21 and disconnected-endpoint misses from
162 to 38. All 17 additional repeat positives from D16 to D24 came from
circle passage. Rectangle passage had the largest graph but no further
repeat gain beyond D12. The 95% free-space target was not met on average.

## Reproduce in a fresh directory

The archived run overlapped some phases. The sequential commands below use
the final seeds directly, with up to six concurrent scene workers per phase.
The wrapper samples host available and service memory once per second and
stops a worker below 12 GiB available or above 26 GiB service usage.

```bash
set -eo pipefail
source ~/.venvs/planar3r-drake/activate-planar3r.sh
o=results/planar3r/np_seeding_repro
mkdir "$o"
cp results/planar3r/np_seeding_01/run.sh "$o/"
for phase in samples generate evaluate graph confirm repeat; do
  systemd-run --user --pipe --wait --collect --working-directory="$PWD" \
    -p MemoryHigh=24G -p MemoryMax=30G -p MemorySwapMax=0 -p Nice=5 \
    /bin/bash "$o/run.sh" "$phase"
done
python -B -m scripts.summarize_planar3R_np_seeding "$o"
python -B -m scripts.summarize_planar3R_np_seeding "$o" --followup
```
