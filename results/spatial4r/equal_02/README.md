# Equal-link spatial 4R pilot, 21 December 2026

This pilot evaluates the existing M4 cost with epsilon 0.01 against M1–M3.
The research question is whether recovery improves consistently at a modest
length increase relative to M1. A length-constrained optimum is future work.
There is no prespecified threshold for acceptable length increase. All
counts include every scheduled single lock and exclude off-cover fallback.
This is an exploratory set of four related tasks, separate from WS pilots.

## Robot and protocol

The custom standard-DH model uses a = [1, 1, 1, 1] m, d = [0, 0, 0, 1] m
and alpha = [90, -60, -90, 0] degrees. The task specifies XYZ only.
Each joint is selected with probability 1/4 conditional on one lock.
Each path has ten arc fractions per joint. The four reliability inputs
are 0.75. The chart is nonperiodic, without artificial joint limits or
self-collision. Only angular seed templates are shared with the earlier
pilots. All Cartesian geometry and IRIS regions were regenerated.
The first two tasks use midpoint spheres. The last two obstruct some
goal configurations. See [protocol](protocol.json).

## Offline

Mean cover generation, expansion and safety screening took 73.52 s.
Goal-directed expansion raised coverage of the safe design samples from
264/952 to 866/952 (90.97%). Mean sampled global free-space coverage was
1.37% and local coverage was 35.63%. All four accepted covers passed the
sampling checks. On 192 covered test locks, M4 matched the numerical
slice result on 192, M3 on 189 and M2 on 188. These are checks within
the same cover, with finite numerical IK. They do not certify completeness.
See [offline data](offline.csv).

## Online

All 16 plans passed. Mean setup time was 4.48 s. Each stage used 100
rounded paths and 150 trials. M4 median recovery latency was 55.79 ms,
P95 78.97 ms. [Online data](online.csv) · [Matched tasks](paired.csv)
· [Summary](summary.json)

| Method | Slice /160 | Rate | Mean length (rad) | Prepared (s) |
|---|---:|---:|---:|---:|
| M1 length | 56 | 35.00% | 1.107 | 11.40 |
| M2 kinematic | 72 | 45.00% | 1.102 | 9.93 |
| M3 safe IK | 84 | 52.50% | 1.206 | 9.66 |
| M4 connected | 95 | 59.38% | 1.760 | 9.75 |

M4 won twice, tied once and lost once against M3. It gained 11 successes
overall, but 13 came from task 2 alone. M4 mean length was 58.97% above M1.
Median per-task increase was 9.05%. Task 2 reached 4.167 rad vs 1.021 rad
for M1. The current results do not establish stable superiority or a
consistently small length penalty. The first two tasks had identical M2
and M3 weights. M1 is an approximate length baseline.

## Coverage diagnosis

[Per-task counts](coverage_diagnosis.csv) classify 73 of 640 attempted
recoveries that returned a coverage failure. Thirty had no found safe goal
inside the cover. Thirty-nine had a covered goal and no connection found.
Four locks share one M3 configuration on task 2 with maximum halfspace
violation 1.88e-8, within nominal validation tolerance 1e-7 but outside
recovery membership tolerance 1e-8. These are reported separately.
No tolerance was relaxed. M4 alone had three connection failures and one
missing covered goal. Its remaining failures were 55 IK search misses and
6 geometric exclusions. Increasing IK starts from 24 to 256 on all 313
non-excluded failures yielded no new recoveries. A numerical miss is
inconclusive.

For additional coverage, prioritize chains of overlapping parents through
safe intermediate states on locked slices. Select seeds using separate
offline samples, check overlap at the locked angle and rerun safety checks.
Then fill uncovered safe goal-curve runs. Use the same frozen cover for all
methods. Keep graph size and solver budget visible. Do not select seeds
from these evaluation failures or silently drop difficult cases.

## Solver sensitivity and reproduction

A separate 1,000/1,500 rerun of M1 on all four frozen graphs yielded
lengths 0.768, 0.800, 0.949 and 0.743 rad and 18, 18, 10 and 0 recoveries
of 40 respectively. On task 2, increasing both M4 stage budgets to the
same values reduced weighted cost from 0.4692 to 0.3308 and length from
4.167 to 1.643 rad, while recovery fell from 33 to 26 of 40. This
diagnostic was triggered by the observed outlier. No original outcome
was replaced. The length comparison is sensitive to rounding budgets.
[Replay log](budget.log) · [Regression log](regression.log)

Run from the repository root in the licensed Drake environment. The
dedicated driver selects the equal robot. Historical standalone commands
still default to ftwmax and require an explicit --robot equal for this
geometry. The pilot launcher checks available memory every second and
terminates below 12 GiB available. Each service has a 12 GiB limit and
cannot add swap. The recorded run had at least 42.6 GiB available.
The focused regression suite passed 62 tests.

```bash
set -e
source ~/.venvs/planar3r-drake/activate-planar3r.sh
out=results/spatial4r/equal_repeat
mkdir "$out"
cp results/spatial4r/equal_02/{run.sh,run_file.sh,batch.sh,budget_replay.py,coverage_diagnosis.py} "$out/"
python -B -m scripts.spatial4R_equal "$out" freeze
run_step() {
  systemd-run --user --pipe --wait --collect --working-directory="$PWD" \
    -p MemoryHigh=8G -p MemoryMax=12G -p MemorySwapMax=0 -p Nice=5 \
    /bin/bash -c 'source ~/.venvs/planar3r-drake/activate-planar3r.sh && bash "$@"' _ "$@"
}
for i in 0 1 2 3; do
  run_step "$out/batch.sh" "$i"
  run_step "$out/run.sh" retest$i scripts.spatial4R_pilot_checks "$out/$i" online
  run_step "$out/run.sh" length_check$i scripts.spatial4R_equal "$out" length_check "$i"
done
run_step "$out/run.sh" connected_check2 scripts.spatial4R_equal "$out" connected_check 2
run_step "$out/run_file.sh" budget "$out/budget_replay.py"
run_step "$out/run.sh" summary scripts.summarize_spatial4R_equal "$out"
PYTHONPATH=. python -B "$out/coverage_diagnosis.py"
```
