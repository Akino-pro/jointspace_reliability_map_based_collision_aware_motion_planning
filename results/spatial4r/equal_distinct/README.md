# Equal-link 4R comparison on distinct weight maps

## Eligibility and interpretation

The main table [distinct.csv](distinct.csv) retains only scenes where each
pair from M2, M3 and M4 has different weights on at least one reachable
region (absolute difference above 1e-9). M1 uses unit cost throughout.
The check uses no success labels, chosen paths or path lengths. The
[screening log](screening.csv) retains all evaluated scenes including
five exclusions. The old ten were screened retrospectively. Five new
scenes were screened before planning. All five replacements passed, so
the five additional reserve specifications were unused. All included
scenes have a sphere obstructing some goal configurations. Inference
is conditional on this design. The tasks share a seed corridor family.

[Weight and path comparison](weight_effect.csv) reports region counts
and the fraction of each selected path on segments where M3 and M4
differ, using the actual route assignment. These fractions are diagnostic.
Paths with zero exposure, identical paths and ties remain in the cohort.
The constant 1.01 is shared. A region with score R costs 1.01 - R per
radian under each reliability objective. With the present reliability
inputs, scores for 0, 1, 2, 3, 4 recoverable joints are 0, 4/7, 5/7,
6/7 and 1. These are model scores. The reported recovery rate counts
successes across ten positions and four equally likely locks per path.

## Experiments and exceptions

The dev group reuses the two eligible equal_multistart tasks. The old
group reuses three eligible equal_holdout tasks. New indices 0 through
4 use the same nominal best-of-four settings with stage seed pairs
00, 01, 10 and 11, 100 paths and 150 trials per stage. They keep
epsilon 0.01 and use IRIS-only recovery. Repeated first-stage calls
with identical weights and seed are reused within each worker. Some
seed pairs were run in parallel. Query times sum the four recorded
runs, excluding setup, parallel duplicate work and unsuccessful initial
batches. Timings should not be pooled with uncached historical batches.
On task 4 a redundant second computation of seed pair 11 was stopped.
The complete result from the parallel worker is used.

On new task 1, zero goals remained covered after the initial inset
and expansion. The final screened addition used the safe goal sample
closest in maximum coordinate distance to a parent center.
On new task 3 the original lowest rounded cost failed region membership
checks for all M2–M4 seeds. The standard batch could only plan M1.
The retained original_attempt files document this failure. All four
methods were rerun on that task with the same seeds and budgets, using
an optional validator before accepting an improving candidate. This
keeps the cheapest geometrically valid candidate and never changes the
original tolerance. The corrected run is flagged here as a diagnostic
repair. The solver option defaults to off. Results with and without the
repaired task should be considered separately.

[New offline checks](offline.csv) · [New online runs](online.csv) ·
[New M1 sensitivity](length_check.csv) · [Summary](summary.json) ·
[Tests](tests.log)

## Reproduction

Use a fresh sibling directory with the drivers and the licensed Drake
environment. Set PYTHONPATH to the repository root. Run freeze.py,
then base.py and grow.py for new indices 0–4 using launch.sh, a unique
log label, the driver path and the index. Run screen.py for dev 0–3
and old 0–5. Run jobs.sh 0 1 2 3 4 to screen the new graphs and plan
eligible scenes. Use recheck.sh 3 for the documented failed batch
only in a fresh run. Run routes.sh, summary.py with the result folder
argument, and report.py. Inspect logs and verify all result counts.

## Findings

Use results/spatial4r/equal_distinct/README.md and distinct.csv for
the weight-screened 4R comparison. All three reliability weight vectors
must differ pairwise somewhere in the reachable graph (threshold 1e-9).
The shared constant 1.01 is fixed. Five original scenes were excluded
retrospectively and five new tasks passed before planning. The original
unfiltered data remain separate. All ten retained tasks have goal
obstructions. This is a conditional, exploratory comparison.

Offline for five replacements. Mean cover preparation 105.40 s, sampled
safe goals covered 595/828. Online for five replacements. M1–M4 recovered
79/96/113/119 of 200 each. M4 beat M3 once and tied four times. M4 mean
length was 1.059 rad, 20.0% above matched M1 and 27.8% above the high
budget M1 (0.829 rad). Two high-budget M1 bound gaps are undefined.
M4 summed queries averaged 271.49 s plus 6.40 s setup under parallel load
with stage-one reuse. Median lock response was 61.11 ms. The original
solver failed for M2–M4 on new task 3. All methods on this task were
rerun with candidate validation before selection, keeping the original
tolerance. Without that task M4 vs M3 is 3 wins, 6 ties, 0 losses.

Online ten-task results. M1–M4 recovered 156/210/233/248 of 400 each,
with mean lengths 0.921/1.122/1.198/1.131 rad. M4 won 10/10 vs M1,
6 wins and 4 ties vs M2, 3 wins and 7 ties vs M3. M4 averaged 22.8%
longer than M1. Five pairs of selected paths never traversed different
M3/M4 weights. See weight_effect.csv. The other five tasks gave 98/200
for M3 and 113/200 for M4. See exposed_descriptive.csv. This subset
depends on observed paths and is descriptive only. Do not infer reliable
superiority from it. For future tests, screen geometry using independent
preplanning route samples if more local distinctions are needed.

[Path-dependent subset](exposed_descriptive.csv) · [Ten-task comparison](distinct.csv)

All 99 focused tests passed. Minimum sampled available memory was 27.94 GiB.
