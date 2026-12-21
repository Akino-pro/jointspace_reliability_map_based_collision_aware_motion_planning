# Planar 3R, 30 screened D12 tasks, 21 December 2026

[Task list](protocol.json) · [Screening log](screening.csv) · [Offline data](offline.csv) · [Online data](online.csv) · [Weight comparison](tradeoff.csv)

![Offline agreement and online fault recovery](offline_online.png)

## Selection and scope

The first admissible seed in each of 30 fixed slots was selected before solving.
All tasks have distinct starts and goals, sampled in bounded neighborhoods.
There are 8 circle direct, 7 circle offset, 7 rectangle direct and 8 rectangle
offset tasks. Passage stress cases are outside this population. Of 46 candidates,
15 exceeded 1,000 nodes or 5,000 directed edges and one failed the collision
screen. Rejected candidates took 725 worker seconds in aggregate, outside
per-task timings. No recovery outcome entered selection.

## Offline construction and independent evaluation

D12 uses 12 IRIS-NP regions including adaptive seeds from gaps in recovery
coverage. The inset is 0.04 rad with a half-slack cap at the start. The
screen checks 2 million global draws per task, 5,000 local draws per region
and all vertices. No collisions were found inside accepted covers in these
checks. Sampling alone cannot certify the entire cover.

| Per accepted task | Mean (s) | Median (s) | P95 (s) |
|---|---:|---:|---:|
| Initial IRIS-NP and inset | 4.39 | 3.97 | 6.98 |
| Design sampling | 8.33 | 8.22 | 13.01 |
| Adaptive expansion | 6.60 | 4.56 | 14.19 |
| Safety screen | 2.40 | 2.36 | 2.55 |
| **Audited cover** | **21.72** | **19.51** | **29.66** |
| Standalone map calculation during audit | 0.37 | 0.37 | 0.43 |
| Graph preflight during selection | 13.35 | 13.89 | 17.00 |

Mean coverage of uniformly sampled collision-free configurations was 89.66%.
Standalone map calculation and preflight measure work repeated inside task
setup. Both are diagnostic and excluded from first-use totals. The cover
uses task-specific seeds and design data. A different start or goal can
require repeating this offline work.

Each accepted cover contributed 32 uniform and 32 start-to-IK interpolation
configurations inside the cover with each joint locked in turn. Design
samples were disjoint. The reference searches a 301² grid and then a 501²
grid when needed. M1 has no recovery predictor.

| Predictor vs grid, 5,760 locks | Agreement | Precision | Recall | Positive only in map | Positive only in grid |
|---|---:|---:|---:|---:|---:|
| M2 kinematic | 87.55% | 78.79% | 100% | 717 | 0 |
| M3 collision | 88.19% | 79.66% | 100% | 680 | 0 |
| M4 connected | 93.72% | 99.91% | 86.48% | 2 | 360 |

Both M4-only positives produced [validated recovery paths](grid_miss_replay.json).
The table preserves the original grid labels. Grid search can miss a route.
Of 360 M4 misses, 48 lacked a covered goal and 312 lacked a connected slice.
Joint 3 contributed 220 misses. Each map agreed on all sampled cases with
its own analytic or geometric test. See [offline summary](offline_summary.json).

## Online protocol

Each method uses the same task graph and goal hulls. M1 minimizes length,
M2 uses kinematic reachability, M3 also checks goal collision, and M4 requires
connectivity in the locked slice. The three reliability methods weight length
by ε + 1 − R, with ε = 0.01. Solver order rotates by slot. Each stage uses
100 paths and 150 rounding trials with two MOSEK threads and a 1e−4 relative
gap setting. Rounding gives no global shortest-path guarantee.

The nominal solver skips optional Drake preprocessing and retains only the
best rounded result. On four archived non-passage tasks, M4 mean two-stage
time fell from 131.1 to 8.9 s. All 16 diagnostic plans passed validation.
Routes and recovery counts changed, so the pilot and formal results stay
separate. The 2D recovery solver retains its original settings.

Each trajectory is tested at 1/11 through 10/11 of arc length for each of
three equally likely joint locks. Different paths encounter different lock
states. Recovery first uses the 2D slice, including direct certified segments,
then allows 0.5 s for grid fallback on coverage failures. All successful
paths undergo independent segment checks. Online recovery timing includes
the fallback when invoked and excludes subsequent experimental auditing.

### Online nominal planning

All 120 plans passed. Shared task setup constructs the goal-dependent map,
refinement, adjacency and targets once per task. It averaged 13.39 s
(median 14.02, P95 16.75). Prepared time includes the in-process geometry
cache lookup, both GCS stages and planner checks. Changing endpoints
invalidates that cache. The fourth column adds setup once to each query
as if running that method alone. Cold time sums the audited cover, setup
and prepared query per task. It excludes candidate selection, independent
evaluation, Python process startup and fault replay.

| Method | Prepared mean (s) | Prepared P95 (s) | With setup mean (s) | Cold mean (s) | Mean length (rad) |
|---|---:|---:|---:|---:|---:|
| M1 | 11.71 | 22.79 | 25.10 | 46.82 | 5.55 |
| M2 | 9.27 | 16.94 | 22.66 | 44.38 | 6.86 |
| M3 | 9.24 | 15.91 | 22.63 | 44.35 | 7.25 |
| M4 | 8.64 | 14.53 | 22.03 | 43.75 | 6.81 |

M4 with setup had a P95 of 31.72 s. At least one other objective yielded a
shorter path than M1 in 7 tasks. Timings reflect five concurrent task workers,
with independent offline checks overlapping the start of the batch. Small
timing differences between methods should be interpreted cautiously.

### Online fault recovery

| Method | Slice successes | Grid calls | Grid rescues | Final /900 | Rate | Median (ms) | P95 (ms) |
|---|---:|---:|---:|---:|---:|---:|---:|
| M1 | 365 | 209 | 77 | 442 | 49.11% | 10.80 | 103.15 |
| M2 | 444 | 262 | 102 | 546 | 60.67% | 12.41 | 116.48 |
| M3 | 444 | 304 | 119 | 563 | 62.56% | 17.07 | 123.82 |
| M4 | 604 | 90 | 31 | 635 | 70.56% | 11.57 | 117.25 |

Timings include failures. Successful M4 recoveries alone had median 12.57 ms
and P95 143.28 ms. M4 averaged 35.97 ms across all locks including the 90
grid calls, which averaged 50.16 ms of additional work when invoked. No
fallback timed out. M4 failed on 203 unreachable targets, 3 cases with all
IK solutions in collision and 59 cases without a route found by either
search. The last category does not establish infeasibility.

| Method | Joint 1 /300 | Joint 2 /300 | Joint 3 /300 |
|---|---:|---:|---:|
| M1 | 59 | 144 | 239 |
| M2 | 172 | 137 | 237 |
| M3 | 171 | 155 | 237 |
| M4 | 144 | 203 | 288 |

M4 improved on M3 by 8.00 percentage points overall, with 20 wins, 3 ties
and 7 losses. The paired 95% bootstrap interval was +2.33 to +13.33 points
(20,000 resamples of whole tasks). Gains came from joints 2 and 3. Joint 1
lost 27 successes. M4 paths averaged 6.1% shorter than M3 and 22.6% longer
than M1. These descriptive results apply to the screened task distribution.
See [task comparisons](scenes.csv), [joint counts](joints.csv) and
[paired statistics](online_summary.json).

### Online weight sensitivity

All 90 additional nominal plans passed. The same 30 graphs and goals were
used for each value. The first row repeats the main M4 result.

| ε | Mean length (rad) | Slice /900 | Grid calls | Final /900 | Final rate |
|---|---:|---:|---:|---:|---:|
| 0.01 | 6.81 | 604 | 90 | 635 | 70.56% |
| 0.10 | 6.33 | 573 | 98 | 607 | 67.44% |
| 0.50 | 5.78 | 494 | 125 | 539 | 59.89% |
| 1.00 | 5.52 | 471 | 141 | 528 | 58.67% |

Among the tested weights, 0.01 had the highest observed recovery rate.
At 0.10 the mean path shortened by 7.0% and recovery fell by 3.11 points.
This comparison is exploratory. Keep the original 0.01 result primary.

## Validation and reproduction

The two batches comprised 210 nominal plans and 6,300 fault trials. All
successful paths passed independent checks. All four phases exited cleanly.
Minimum sampled available system memory was 39.28 GiB. The selected
regression suite passed 101 tests. See [reproduction steps](REPRODUCE.md)
and [test log](tests.log).
