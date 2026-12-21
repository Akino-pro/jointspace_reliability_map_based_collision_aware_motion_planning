# Formal 3R and 4R comparisons

[Figure](comparison.png) · [Methods](summary.csv) · [Paired differences](paired.csv) · [Per scene](scenes.csv)

Use the project Drake environment with PYTHONPATH set to the repository root.
On a fresh checkout run both archive restore scripts in scripts/ with --restore.
Run `python results/comparison/summarize.py` from the repository root.

The 30 planar tasks use 30 locks per method and the 20 spatial tasks use 40.
The 3R original analysis includes bounded grid fallback. The pre-grid rows
retain the same nominal paths and count only successes within the stored
IRIS slices. Use pre-grid for comparison with 4R, which has no fallback.
The task distributions, robot models and planning budgets differ. Compare
methods within cohorts. The 4R cohort uses the first 20 eligible tasks among
180 candidates, 22 of which passed the geometry and graph-size filters.
This selected goal-obstruction family cannot estimate performance across
arbitrary scenes.

Lengths are in joint-space radians. Nominal length averages all valid initial
plans, one per task and method. Successful length pools only successful
recoveries and uses the stored validated waypoints. Common length restricts
to successes by all four methods at the same scene, failed joint and relative
arc position. Actual configurations can differ. Failures count against the
recovery rate and never enter either recovery length. For each bootstrap
draw, resample entire scenes jointly across methods and recompute pooled
means and rates. Intervals use 20,000 percentile draws, seed 20261221,
without multiple-comparison adjustment. Differences are M4 minus baseline.
The recovery column in paired.csv is in percentage points.

Build time covers offline generation, expansion and checks for selected
tasks. Setup is graph preparation, separate from prepared online planning.
For 4R, prepared time sums the four seed-pair runs with stage-one reuse.
Response quantiles use all lock attempts. Parallel load affects time.
Screening rejected candidates is excluded from per-task times.

## Diagnostic reruns

Run check_routes.py with argument 83 and then 124, followed by replay_extra.py.
The two high-ratio scenes were selected after seeing results. Each rerun
changes both budget (400/600 per stage) and seed (22 and 33), while
preserving the map, targets, candidate validation and epsilon 0.01.
Rank feasible candidates by integrated M4 cost before the 40-lock replay.
The diagnostic results do not replace the formal four-seed runs.

| Scene | Original length | New length | Original cost | New cost | Successes before and after |
|---|---:|---:|---:|---:|---:|
| 83 | 3.075 | 2.255 | 0.24166 | 0.23406 | 36 to 34 |
| 124 | 2.896 | 1.942 | 0.39238 | 0.33698 | 31 to 28 |

Both original searches missed lower-cost solutions. Scene 83 also had a
1.246 rad M4 candidate at cost 0.33790, which lost the objective comparison.
The extra solves cannot isolate the effect of budget from seed, establish
global optimality or guarantee that lower cost improves measured recovery.

## 7R geometry pilot

Run pilot7.py once without arguments and once with 256. Both runs use
the existing three-region 60 cm / 90 degree full-pose checkpoint. A
32-start goal trace found one branch and 87 of 94 safe branch samples
inside the cover. The 15,000 hit-and-run checks found no collisions.
The reference robot has unequal reliability defaults. A temporary 6/7
per-joint value checks lookup symmetry only. No project defaults changed.

The connected interval predictor was evaluated at the start and three
region centers for each of seven locks. At both 24 and 256 locked IK
starts, five predicted positives recovered and 23 predicted negatives
returned ik_search_failed. These four configurations are a smoke test.
A failed numerical IK search cannot certify infeasibility. This is not
a nominal path ablation. Before a formal comparison, build a shared
M1–M4 graph with equal failure weights and test multiple task layouts.
