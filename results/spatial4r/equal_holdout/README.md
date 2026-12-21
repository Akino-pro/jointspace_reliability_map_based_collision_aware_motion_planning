# Equal-link spatial 4R, six new tasks

## Scope and frozen protocol

[Protocol](protocol.json) records all six scenes before IRIS generation
and online planning. The equal-link DH model, epsilon 0.01, equal
single-joint lock probabilities, and IRIS-only recovery are unchanged.
The first three scenes have midpoint spheres and the last three obstruct
goal configurations. Geometry uses distinct endpoint perturbations,
base yaw offsets and one mirrored angular template. All six passed
the geometry-only filter on the first draw. These are related tasks
derived from one seed corridor family. They test within-family transfer.
They cannot establish generalization to arbitrary robots or clutter.

## Offline checks

Initial safe goal design samples covered 314/1341. After up to two
goal additions and one final bridge or goal attempt, 1092/1341 were
covered. All six final additions passed safety checks. Each screened
region was checked at vertices and with 5,000 samples. Global and
local probes were repeated on the final cover. These finite checks
do not certify the full IRIS volume. Across 288 covered validation
locks the connected prediction agreed with the numerical recovery
planner in 288 cases. The same cover and finite IK are used by both.

Two offline implementation issues were resolved without changing
task geometry. On zero-based scene 1 there were no initial covered
goal samples, so expansion starts from the frozen safe reference.
On scene 3 the second seed was too close to an obstacle for Drake's
configuration-space margin. The optional region was rejected. Earlier
failed attempts and logs are retained. Reported build times include
base generation, inset checks, the completed expansion pass and the
final augmentation including coverage probes. They exclude failed
attempts and the separate 48-lock validation per scene.

## Online checks

The four seed pairs 00, 01, 10 and 11 each use 100 paths and 150 trials
per stage. Each method keeps its own minimum-cost feasible route.
The selected paths are frozen before the 40 lock tests per method
and task. The 1,000/1,500 single-run M1 sensitivity check is separate.
Its fixed-endpoint bounds were inconsistent on scenes 4 and 5 by
1.52e-6 and 4.56e-6 rad. Keep the validated lengths and leave those
gaps undefined. None of the query comparisons certifies a global
optimum. Query time sums the four sequential runs per method and
excludes shared setup. Parallel load affects measured times.

[Offline](offline.csv) · [Paired tasks](paired.csv) · [Online](online.csv)
· [Length checks](length_check.csv) · [Summary](summary.json)

## Reproduction

Use a fresh sibling directory with the drivers in this folder and
the previous equal_multistart results in place. From the repository
root in the licensed environment, run freeze.py with PYTHONPATH set
to the project root. Run base.py for indices 0 through 5, followed by
grow.py for each index. Invoke each via bash "$d/launch.sh" with
a unique log label, driver path and index. Run audit.sh and online.sh,
then cross.sh and python "$d/summary.py" with PYTHONPATH set as above.
The launcher checks available memory each second, caps each service
at 12 GiB and prevents new swap use by that service. retry.sh is only
for the historical interrupted expansion passes. The corrected base
driver already handles both cases.

## Results

See results/spatial4r/equal_holdout/README.md. Six new tasks were
frozen before planning, with three midpoint and three goal-obstruction
spheres. They share the prior corridor family. All six were retained.
Four seed pairs per method, 100/150 per stage, epsilon 0.01, equal
joint locks, IRIS-only recovery. No selection by observed recovery.

Offline. Mean cover build and screening 84.92 s excluding failed
attempts and separate validation. Safe goal samples 314/1341 to
1092/1341. Mean global/local coverage 1.39%/38.03%. Connected
prediction matched 288/288 numerical checks inside the covers.
Initial zero-hit expansion and insufficient seed margin are now handled.

Online. M1–M4 recovered 111/152/153/155 of 240 per method. M4 won
6/6 against M1 and won 2 with 4 ties against M3. M4 mean length
1.034 rad vs matched M1 0.833 (+24.0%) and high-budget M1 0.822
(+25.7%). Four M4 queries summed to 103.76 s on average, excluding
5.42 s setup. Median M4 lock response 66.61 ms. Four of 96 seed
queries failed on task 0 (two each M2 and M3), with all 24 final
plans valid. No observed feasible peer was cheaper under M4 by more
than 1e-6. This does not establish global optimality. M4 had zero
coverage failures and M3 had one. Task 2 gave identical weighted
graphs for M2–M4. M4's 85 failures comprised 70 numerical IK misses,
13 geometric exclusions and 2 with only colliding IK goals found.

Exploratory ten-task totals including the four development cases were
172/242/248/259 out of 400. M4 vs M3 was 5 wins, 4 ties and 1 loss.
Mean M4 length was 21.4% above matched M1. The new six show a clear
gain against M1 and very limited separation from M2/M3. Do not claim
stable superiority over M3. A useful next diagnostic is to measure
how often safe IK exists but the locked slice is disconnected on
independent geometry samples, keeping the full cohort visible.

All 49 focused tests passed. Minimum sampled available memory was 37.27 GiB.
