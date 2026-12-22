# Small reliability offsets on planar 3R

[Summary](summary.csv) · [Per scene](scenes.csv) · [Candidate pool](pool.csv) ·
[Vector figure](sensitivity.pdf)

## Question and controls

The M4 edge weight is 1 − R + ε. At R = 1, ε makes the length cost
positive. At R = 0, the weight is 1 + ε. For a fixed route, changing ε
adds a term proportional to its entire joint-space length. Small offsets
can therefore break ties or alter a near tie. Decreasing the offset has
no general monotonic implication for replay success.

Reuse all 30 [formal D12 tasks](../formal_d12_30/README.md), maps,
partitions, targets, equal single-lock probabilities and seed pair 00.
Read the archived M4 plan at 0.01. Use the original two-stage solver
for 0.001 to 0.000001, with 100 rounded paths and 150 trials per stage
and two MOSEK threads per worker. Rotate the four new offsets by scene
index. Recovery retains 200/300 and uses only IRIS slices. The baseline
uses slice_success and slice_seconds before any fallback. All offsets
use 10 interior arc fractions on each of the three joints. Nominal and
recovery lengths are joint-space radians. Common lengths match all five
successful recoveries by scene, relative fraction and failed joint.
Actual configurations may differ. No new IRIS construction is charged.

Use native selection for the main comparison. Report all planning failures
separately. Compare recovery on tasks with five valid plans, resampling
whole paired scenes 20,000 times with seed 733101. Gain, wins, ties and
losses compare each offset to 0.01. Intervals are exploratory and unadjusted.
The relative gap is the final-stage bound gap on a selected target.
It does not measure numerical accuracy or certify the end-to-end optimum.

## Fixed candidate pool diagnostic

Each scene supplies five validated routes. For a route returned at ε₀,
score it at ε with its recomputed cost plus (ε − ε₀) times route length.
Keep its region assignments fixed. Compare all five candidates by cost
alone, using the original order to break exact ties. Use the selected
route's recorded replay labels without another solve. The cheaper_peer
column counts cost improvements above 0.000001. This limited pool tests
sensitivity to the available routes. It gives neither exhaustive path
search nor new independent samples. The formal scores stay unchanged.

## Reproduction

Run from the repository root. Restore the original D12 inputs if needed.
The compact archive contains only new raw results, logs and memory samples.

```bash
e=results/planar3r/epsilon_small
python3 scripts/planar3r_archives.py --restore
python3 "$e/prepare.py"
python3 "$e/pack.py" restore
python3 "$e/report.py"
python3 "$e/plot.py"
source ~/.venvs/planar3r-drake/activate-planar3r.sh
PYTHONPATH=. python -B "$e/verify.py"
```

For a new run copy only the scripts into a new sibling directory and
invoke start.sh with bash. After completion run report.py, verify.py and
plot.py, then pack.py pack. The main service samples memory every 0.5 s,
uses a 20 GiB hard limit, 16 GiB soft limit and no swap. It gates new
workers on system available memory above 24 GiB and usage below 13 GiB.
The archived baseline ran with up to five workers and the small-offset
study with up to ten. Treat online wall times as descriptive.

## Results on 22 December 2026

![Offset comparison](sensitivity.png)

| ε | Recovered / 900 | Gain vs 0.01 in pp [95% interval] | Nominal rad | Matched recovery rad | Query mean s | Pool recoveries |
|---:|---:|---:|---:|---:|---:|---:|
| 0.01 | 604 | reference | 6.810 | 2.596 | 8.64 | 623 |
| 0.001 | 597 | −0.78 [−4.33, 3.22] | 6.457 | 2.723 | 10.86 | 624 |
| 0.0001 | 596 | −0.89 [−4.44, 2.78] | 6.506 | 2.763 | 12.24 | 624 |
| 0.00001 | 606 | +0.22 [−3.44, 4.22] | 6.508 | 2.546 | 11.36 | 625 |
| 0.000001 | 614 | +1.11 [−1.89, 4.33] | 7.007 | 2.404 | 12.76 | 625 |

All 150 plans passed. The 467 common successes here match the five M4
settings only. Their denominator differs from the four-method comparison.
The smallest offset won 10 scenes, tied eight and lost 12 against 0.01.
It had the highest aggregate recovery and longest mean nominal path.
Every paired gain interval includes zero. This test cannot establish
equivalence or a uniformly better offset.

In 115 of 150 scene-offset combinations a peer route cost less under
the same objective by more than 1e-6. Across offsets the fixed-pool means
ranged from 6.351 to 6.367 rad and counts from 623 to 625. Candidate
discovery matters here. Keep the original 0.01 for the primary study.
The four new settings took 239 seconds of batch wall time with 7.872 GiB
sampled peak and 37.613 GiB minimum system available memory.
