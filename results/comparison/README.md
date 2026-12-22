# Recovery after one joint locks on 3R, 4R and 7R arms

M4 improved mean recovery over every baseline in each screened task family.
Compared with M1 it won 29 of 30 planar tasks, 20 of 20 spatial 4R tasks
and 19 of 19 complete spatial 7R tasks. The largest recovery gain and the
largest nominal length cost both occurred on 4R. These experiments support
a recovery advantage under equal joint failure probabilities. They do not
establish maximal recovery or a small length penalty across robot designs.

[Vector figure](comparison.pdf) · [Method estimates](summary.csv) ·
[Paired intervals](paired.csv) · [Per scene](scenes.csv) ·
[Per joint](joints.csv) · [Timings](timing.csv)

![M4 minus each baseline within each robot family](comparison.png)

## 1. Recovery and length

M1 minimizes nominal length. M2 weights kinematic feasibility. M3 includes
collision-free goal feasibility. M4 also requires connectivity through
IRIS slices. All four methods face the same single-lock evaluation with
each joint equally likely. Test ten interior arc fractions k/11, k from
1 to 10, and every joint. Use only recovery in the stored IRIS-NP cover.

| Arm | Method | Recovered / attempted | Recovery | Nominal mean (rad) | Matched recovery mean (rad) | Matched median (rad) |
|---|---|---:|---:|---:|---:|---:|
| 3R | M1 | 365 / 900 | 40.56% | 5.553 | 2.292 | 1.817 |
| 3R | M2 | 444 / 900 | 49.33% | 6.860 | 2.368 | 1.895 |
| 3R | M3 | 444 / 900 | 49.33% | 7.253 | 2.484 | 1.955 |
| 3R | M4 | 604 / 900 | **67.11%** | 6.810 | 2.420 | 1.737 |
| 4R | M1 | 229 / 800 | 28.63% | 1.025 | 1.179 | 0.743 |
| 4R | M2 | 300 / 800 | 37.50% | 1.394 | 1.162 | 0.834 |
| 4R | M3 | 324 / 800 | 40.50% | 1.583 | 1.112 | 0.768 |
| 4R | M4 | 489 / 800 | **61.13%** | 1.537 | 1.114 | 0.745 |
| 7R | M1 | 1073 / 1330 | 80.68% | 0.377 | 0.380 | 0.227 |
| 7R | M2 | 1106 / 1330 | 83.16% | 0.430 | 0.432 | 0.254 |
| 7R | M3 | 1106 / 1330 | 83.16% | 0.440 | 0.440 | 0.256 |
| 7R | M4 | 1199 / 1330 | **90.15%** | 0.467 | 0.446 | 0.262 |

Nominal length uses one valid initial plan per method and task. Recovery
length uses validated successful paths only. Match the same scene, locked
joint and relative arc fraction across all four methods. This leaves 174
matched events on 3R, 163 on 4R and 1,048 on 7R. The configurations can
differ because the nominal paths differ. Failed recoveries count in the
rate denominator and contribute no length. The matched subset favors
events all methods can solve. The separate successful_rad column in
summary.csv includes all successes for each method.

## 2. Paired recovery gains

Each cell gives M4 minus the baseline in percentage points, a 95% interval
in brackets, then scene wins / ties / losses for M4.

| Arm | M4 vs M1 | M4 vs M2 | M4 vs M3 |
|---|---|---|---|
| 3R | +26.56 [21.22, 31.78] · 29/0/1 | +17.78 [13.00, 22.67] · 26/2/2 | +17.78 [12.33, 23.00] · 26/1/3 |
| 4R | +32.50 [26.75, 38.63] · 20/0/0 | +23.63 [17.50, 29.75] · 20/0/0 | +20.63 [13.50, 28.13] · 18/1/1 |
| 7R | +9.47 [7.07, 12.03] · 19/0/0 | +6.99 [4.74, 9.40] · 18/1/0 | +6.99 [4.59, 9.55] · 18/1/0 |

Resample whole scenes jointly across methods, preserving the dependence
among locks. Use 20,000 percentile draws with NumPy seed 20261221 and
recompute pooled statistics in each draw. These exploratory intervals
have no multiplicity correction. The original 7R report uses a different
bootstrap seed and generator. Counts and point estimates agree. Retain
separate estimates by family because selection and search effort differ.

## 3. Path length trade-off against M1

Relative change is the ratio of pooled means minus one. The scene median
instead summarizes the individual nominal length ratios in
[length_by_scene.csv](length_by_scene.csv).

| Arm | Nominal change [95% interval] | Median scene change | Matched recovery change [95% interval] |
|---|---:|---:|---:|
| 3R | +22.64% [12.76, 32.76] | +25.11% | +5.59% [−9.39, 20.21] |
| 4R | +50.00% [33.34, 71.91] | +42.20% | −5.49% [−10.43, 1.20] |
| 7R | +23.82% [20.47, 26.90] | +25.18% | +17.41% [10.54, 25.67] |

The 3R and 4R intervals for matched recovery length include zero. The 7R
interval indicates longer recoveries for M4 on this subset. Seven of 20
4R nominal paths exceeded M1 length by more than 50%. The 4R result
therefore warrants attention beyond the two diagnostic outliers below.

## 4. Offline construction and online timing

| Arm | Tasks | Offline cover mean (s) | Task setup mean (s) | Prepared M4 mean (s) | Lock response median / P95 (ms) |
|---|---:|---:|---:|---:|---:|
| 3R | 30 | 21.72 | 13.39 | 8.644 | 11.53 / 103.35 |
| 4R | 20 | 78.43 | 4.78 | 59.930 | 54.05 / 116.25 |
| 7R | 19 | 115.82 | 5.55 | 0.688 | 149.84 / 204.17 |

Coverage construction includes generation and validation on selected
tasks. Use 3R audited_cover_s, 4R build_s and 7R initial build and validation
plus grow_wall_s. The latter includes trace preparation, expansion and final
validation. Charge shared task setup once, including 7R pruning. Prepared
queries exclude that setup. Changed starts or goals can require rebuilding
task-specific data. Response quantiles include failed attempts. Screening
costs of rejected scenes are excluded. Parallel loads, graph sizes, seed
schedules and task families differ. These times cannot establish scaling
with joint count.

## 5. Cohorts and remaining experimental questions

| Arm | Intake and goal | Nominal budget per stage | Recovery budget |
|---|---|---|---|
| [3R](../planar3r/formal_d12_30/README.md) | 30 of 46 planar candidates, point goal, circles and rectangles | 100/150, seed pair 00 | 200/300 before grid fallback |
| [4R](../spatial4r/equal_formal/criteria.json) | First 20 of 22 eligible among 180 candidates, spatial point goal | 100/150, pairs 00, 01, 10, 11, first-stage reuse, minimum native cost | 100/150, 24 IK starts |
| [7R](../spatial7r/equal_formal20/README.md) | 20 of 21 candidates, single-sphere corridor, full pose, 19 complete | 100/150, pair 00, shared center pruning | 100/150, 24 IK starts |

- **Length claim.** No acceptable excess over M1 was specified. Before
  claiming a small penalty, define a length tolerance independently of the
  results. The highest-value follow-up is a paired 4R trade-off study with
  fixed scenes, covers, seeds and budgets. Keep the current objective as
  the primary comparison. The two post-hoc reruns below cannot establish
  the trade-off across the cohort.
- **Joint-specific behavior.** M4 recovered 143/300 first-joint locks on 3R,
  compared with 163 for M2 and 166 for M3. Gains on joints 2 and 3 offset
  this loss. Report the equal-probability result and avoid claiming an
  improvement for every joint. A per-joint study is needed for reweighting.
- **Scope.** No further runs are required to describe these screened
  comparisons. Broader claims would need new held-out task families with
  selection independent of weight separation. Claims about dimensional
  scaling would also need comparable seed budgets and timing conditions.

### Alternative scoring and missing plans

The original 3R fallback analysis remains in the CSVs as 3R original. It
gave 442/546/563/635 recoveries per 900. The main tables use 3R pre-grid.
On 7R, M1 failed its nominal relaxation on index 2 after retry. Its missing
path supplies no lock events. Across all 20 tasks, M2/M3/M4 achieved
1166/1166/1263 of 1400, and M1 achieved 1073/1330 on 19. The separate
[dual-form check](../spatial7r/equal_formal20/sensitivity.json) would bring
M1 to 1133/1400. No diagnostic was substituted into the main comparison.

## Reproduction

Run `python3 results/comparison/summarize.py` from the repository root
with NumPy and Matplotlib. The comparison reads the frozen 3R, 4R and 7R
archives directly and checks their digests. For raw-path inspection or
the historical diagnostics below, first run
`python3 scripts/experiment_records.py --restore`. This creates missing
files only and checks for conflicting local edits.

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

## Historical 7R geometry pilot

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
a nominal path ablation.
