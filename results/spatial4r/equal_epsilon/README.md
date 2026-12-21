# M4 epsilon sensitivity on equal-link spatial 4R

## Protocol and offline controls

Use the same four expanded IRIS-NP covers, robot, targets and partitions
as [the stage seed diagnostic](../equal_multistart/README.md). No offline
regions were regenerated. Each joint is equally likely conditional on
a single lock. All recovery paths must stay in the cover.

The nominal M4 cost is the sum over segments of length times
(1 + epsilon - connected score). Only the M4 weight changes here.
M1 remains unweighted. M2 and M3 retain their prior epsilon of 0.01.
This is a sensitivity study and cannot establish a preferred weight
on unseen tasks.

Each scene uses four two-stage solves at 100 rounded paths and 150
rounding trials per stage, crossing seeds 0 and 1. Choose the lowest
native cost before replay. Reuse the corresponding controls from
equal_multistart. Report the sum of four query times per scene,
excluding shared setup. Parallel load and historical machine load
differ. These are compute-time comparisons with no latency guarantee.

## Online evaluation

The original grid checks arc fractions j/11 for j from 1 through 10.
The shifted grid checks 0.05, 0.15, ..., 0.95 on the selected paths.
Both test all four joints at each point. Each grid has 160 trials per
condition. The second grid is a sensitivity check on the same paths.
The two grids are correlated and should be reported separately.

[Paired results](paired.csv) · [Summary](summary.csv) · [Tests](tests.log)

## Solver diagnostic

For each task, pool all 16 M4 outputs from the four weights and four
seed pairs. Re-evaluate cost at each epsilon using
C(new) = C(old) + (new - old) times length. Choose by cost alone.
A positive gap above 1e-6 in [pool.csv](pool.csv) witnesses a feasible
alternative missed by the corresponding four native solves. The pool
has a larger search budget, and it provides no global certificate.
Only the original grid is used for this secondary comparison.

## Reproduction

Run from the project root in the licensed environment. Copy the Python
and shell drivers to a fresh sibling folder d, leaving equal_factor
and equal_multistart available. Run bash "$d/batch.sh", then bash
"$d/check_all.sh" and python "$d/summary.py". The two batches can
overlap as long as each selection manifest is published before its
new locks are evaluated. The launchers monitor available memory each
second, apply a 12 GiB limit per service and disable new swap for it.

## Findings

The equal-link 4R study held the expanded IRIS-NP maps fixed, with
no new offline generation. See results/spatial4r/equal_epsilon/README.md.
Only M4 epsilon changed. Each method selected by native cost across
four stage seed pairs at 100/150 per stage. On the four repeated tasks,
M1/M2/M3 recovered 61/90/95 of 160. M4 at 0.01/0.05/0.10/0.20 recovered
104/97/90/85, with mean lengths 1.266/1.233/1.098/1.101 rad. Shifted-grid
counts were 104/96/90/87 vs 96 for M3. The two grids share trajectories.
Mean sums of four M4 queries were 80.1/88.2/94.6/87.5 s, excluding
roughly 5.4 s shared setup. Parallel load differed across batches.
Keep 0.01 as the provisional default. M4 at 0.01 beat M3 on three of
four original-grid tasks and averaged 18.4% longer than matched M1.
The stronger 1000/1500 M1 control still gives a 53.5% overhead.
In 11 of 16 task-weight combinations a path found at another weight
was cheaper under the current weight. Re-scoring the same candidate
pool gave 99/98/98/91 recoveries. Thus search affects apparent weight
sensitivity. Freeze settings before testing fresh tasks. No claim of
stable superiority or optimal epsilon follows from this pilot.

The batch added 48 nominal solves, 1,920 original-grid and 1,120 shifted-grid lock tests. All 48 focused tests passed. Minimum sampled available memory was 38.80 GiB.
