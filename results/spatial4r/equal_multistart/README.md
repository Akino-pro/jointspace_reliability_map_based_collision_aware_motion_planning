# Stage-specific rounding on the expanded equal-link 4R maps

This diagnostic uses the four frozen [expanded graphs](../equal_factor/README.md).
The robot, epsilon, failure law, IRIS-only recovery and 10 arc fractions
per joint are unchanged. All four methods use their own original cost.
No new offline IRIS construction is required.

## Protocol

The two digits in a run identify the first and second Drake rounding
seeds. The first stage chooses a hull route and the projected endpoint.
The second stage fixes that endpoint and includes the first route as a
candidate. The 00 control is reused from equal_factor/replanned. Runs
01, 10 and 11 use 100 paths and 150 trials per stage, as does 00.
The best run minimizes native cost within each method and scene across
those four runs. The order 00, 01, 10, 11 resolves exact ties. The
selection manifest is written before any new lock replay for that scene.
The same first-stage seed must reproduce its route and projected goal.
The wide control uses seed 00 and 400/600 per stage in one solve. The
large control reuses equal_factor/expanded_high with 1000/1500.

The four runs share two first-stage seeds. They are correlated. The sum
of the four caps matches wide, but repeated relaxations, duplicate
routes, and variable numbers of successful samples change the work done.
Query seconds for best sum four sequential queries with setup excluded.
Machine load differed across parallel runs and historical controls.
These are exploratory comparisons on repeated tasks. There is no
optimality certificate from sampling or comparing peer routes.

## Verification and reproduction

In the licensed environment, copy the drivers to a fresh sibling folder.
Use launch.sh with a log label and the Python driver path followed by
its arguments. For each zero-based scene i, run run.py i pair for each
of 01, 10 and 11, then wide.py i wide, evaluate.py i and score.py i.
Run summary.py after all scenes. The launchers check memory once per
second and enforce a 12 GiB per-service cap with no new swap.
The drivers verify common cover, geometry, target and per-method graph
hashes, nominal path safety, fixed-joint recovery trajectories and
native costs. Cross-scoring uses the saved region for each segment.
A cheaper feasible peer witnesses a missed alternative across the full
pipeline. A different endpoint can also change the second-stage problem.

[Summary](summary.csv) · [Regression tests](tests.log)

## Findings

Same four expanded equal-link 4R graphs, unchanged objectives and equal
lock probabilities. No new offline IRIS construction. See
results/spatial4r/equal_multistart/README.md and summary.csv.
Online. Cross stage seeds 0 and 1. Use the lowest native cost of the
four 100/150 solves for each method before recovery evaluation. M1–M4
recovered 61/90/95/104 of 160 each. M4 beat M3 on three of four tasks.
Mean M4 length was 1.266 rad vs 1.070 for M1 (+18.4%). A single 400/600
solve gave 58/97/91/111 with M4 at 1.774 vs 0.927 rad (+91.3%).
The summed M4 query time for four solves was 80.14 s vs 36.26 s for
400/600, excluding graph setup. Timings include unequal parallel load.
The multi-run M1 is relatively weak. Against the 1000/1500 M1 mean
of 0.825 rad, multi-run M4 is 53.5% longer. Avoid a general length
claim. Both stages affect outcomes. A cheaper M4 route can recover
less often. Repeated seed tests on four tasks do not establish stable
superiority. For future tests freeze a common solver protocol before
evaluating new tasks and track M1 solution quality separately.

On task 2, M4 success counts for 00/01/10/11 were 20/22/24/24.
The corresponding costs were 0.61294/0.55193/0.41369/0.41369.
On task 0, holding the projected goal fixed and changing 00 to 01
decreased cost from 0.27634 to 0.24607 and success from 28 to 21.
After native-cost selection a cheaper peer route still existed on
task 0. The matched single 400/600 run had cheaper peers on 0 and 2.
These comparisons only cover the observed candidates.

The batch added 64 paths and 2,560 lock trials. Reused 00 and large
controls contribute 32 more paths and 1,280 locks. Best reuses the
corresponding selected rows. All 46 focused tests passed. Minimum
sampled available memory was 36.27 GiB.
