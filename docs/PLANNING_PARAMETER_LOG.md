# Planning parameters and evidence for the paper

## Reading the results

Record a run's resolved solver settings. A planner default can differ from a
formal protocol. A pair such as 100/150 limits rounded candidates and sampling
attempts in one GCS call. Drake reports the returned candidate count. Its trial
cap does not tell us how many attempts ran. The two stages solve different
problems and their candidate counts are separate. A union-hull first stage
shares the budget across all targets. A per-target first stage repeats a call
for each target.

Representative pruning precedes GCS. The detour multiplier alpha bounds
estimated representative cost relative to a discrete shortest path. The
parameter k counts attempts per target under each objective, with a protected
shortest representative route. Sampling can repeat routes or hit dead ends.
Larger k can increase the size and memory footprint of the final graph.
Changing alpha or k changes which regions and directed edges survive. The
continuous path optimum need not survive. The reliability offset epsilon
affects the objective, independently of those search budgets.

## Experiment ledger

| Experiment | Nominal calls per stage | Recovery budget | Pruning | Evidence |
|---|---|---|---|---|
| 3R D12, 30 tasks | Union-hull 100/150, seed 0 | 200/300 plus optional grid fallback | Common graph | [Protocol](../results/planar3r/formal_d12_30/protocol.json) |
| 4R equal, 20 tasks | Union-hull 100/150, 00, 01, 10, 11 with first-stage reuse | 100/150, 24 IK starts | Common graph | [Batch A](../results/spatial4r/equal_formal/protocol.json), [batch B](../results/spatial4r/equal_formal_b/protocol.json) |
| 7R equal formal, 20 selected, 19 complete | Union-hull 100/150, 00, one failure-only retry | 100/150, 24 IK starts | Center union, alpha 1.2, k=100 | [Design](../results/spatial7r/equal_formal20/design.json) |
| 7R equal pilot, one task | Union-hull 100/150, 00 | 100/150, 24 IK starts | Shared nominal corridor, then optional shared pruning | [Settings](../results/spatial7r/equal_pilot/pruning_protocol.json), [measurements](../results/spatial7r/equal_pilot/pruning_metrics.csv) |

Use 3R pre-grid rows for an IRIS-only comparison. The spatial cohorts use
IRIS-only recovery. Compare M1–M4 within each cohort. Report changes in robot,
task family, search budgets and seed selection when comparing cohorts.
See the [paired formal results](../results/comparison/paired.csv).

## Previous sensitivity checks

- [3R first-stage sweep](../results/planar3r/union_hull_budget_sweep_20261029/README.md).
  On one forward task, changing stage one from 50/75 to 400/600 with stage two
  fixed at 200/300 left the selected goal and final cost unchanged.
  [Both-stage sweep](../results/diagnostics/union_hull_large_budget_20261030/README.md).
  The same cost was obtained at 800/1200, 1600/2400 and 3200/4800 in that
  sweep. This is single-task evidence.
- [4R budget and cover](../results/spatial4r/equal_factor/README.md).
  On four original graphs, 100/150 to 1000/1500 raised M4 from 95 to 103
  recoveries of 160. [Seed comparison](../results/spatial4r/equal_multistart/README.md).
  On expanded graphs, four seed pairs at 100/150 returned shorter average M4
  paths than one 400/600 pair but recovered 104 vs 111 of 160.
  [Post-hoc cases 83 and 124](../results/comparison/README.md) changed both
  budget and seeds. Lower M4 cost did not guarantee better recovery.
- [Earlier 4R alpha study](../results/spatial4r/union_hull_pruning_alpha_comparison_20261030.md).
  The center rule with alpha 1.1 removed a useful region retained at 1.5.
  [Earlier 7R full-pose study](../results/spatial7r/current_60cm90deg_all_methods_20261030.md).
  The methods used different adjacency, pruning, solver and cache settings.
  Report these measurements separately from the equal-link pilot.

## Fields to preserve in later runs

1. Record model and DH, failure probabilities, task and obstacle files, intake
   rules, rejections, seed schedule, cover hash and graph and target hashes.
2. Record IRIS version, seeds, radius, margins, validation samples, SSM trace
   spacing and branches, safe goal hits and denominator, map time, refinement
   limits, and any restricted nominal domain.
3. Record graph before and after pruning, alpha, k, individual method graphs,
   shared union, target reachability, SLP iterations, termination and cache use.
4. Record GCS caps per stage, returned candidate counts, all solver seeds,
   selection rule, feasibility checks, failed solves, ties, cost and length.
5. Record lock locations, IK starts, fallback policy, predictions and failures.
   Report recovery rate over all attempts, length on successes and a matched
   length comparison on common successes. Keep nominal length separate.
6. Separate offline cover, graph setup, representative construction, online
   pruning, nominal queries and recovery. Report memory sampling method,
   concurrency, thread limits, failures and retries. A cached solve excludes
   cache construction. Charge shared work once per four-method comparison.
7. For inference resample paired scenes. Preserve all attempted settings.
   Freeze the selected protocol before new evaluation scenes and label
   exploratory retuning separately.

## Equal-link 7R pilot results, 2026-12-21

The six rows reuse one short task and a common nominal corridor. Two original
IRIS parents covered 27 of 749 safe goal trace samples. The control has 64
regions and 352 directed edges. Each pruned graph combines all four directed
route sets. Both GCS stages use 100/150, seed 0. Each method replays 70 locks.
The figures below are single observations, with no inference across tasks.

| Pruner | alpha | k | Nodes / edges | Sampled MiB | Shared pruning s | Four queries plus pruning s | M4 cost | M4 nominal rad | M4 successes |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Control | – | – | 64 / 352 | 694 | 0 | 71.20 | 0.09480 | 0.6853 | 48 |
| Centers | 1.1 | 100 | 47 / 133 | 245 | 0.24 | 10.06 | 0.09906 | 0.6826 | 53 |
| Centers | 1.2 | 100 | 55 / 181 | 340 | 0.24 | 16.83 | 0.09906 | 0.6826 | 53 |
| Centers | 1.2 | 300 | 55 / 203 | 389 | 0.36 | 19.95 | 0.09908 | 0.6853 | 53 |
| Centers | 1.5 | 100 | 64 / 284 | 495 | 0.25 | 36.14 | 0.09424 | 0.6984 | 43 |
| Intersection SLP | 1.2 | 100 | 64 / 317 | 648 | 3.56 | 57.73 | 0.09474 | 0.6830 | 43 |

Shared pruning includes uncached representative construction. Timings exclude
cover construction and setup. Peak memory is sampled per configuration with
one-second cgroup readings. At alpha 1.2 tripling k added 22 edges and no
M4 recoveries. Increasing alpha to 1.5 at k=100 lowered M4 cost and reduced
recoveries by 10. The coarse map can influence both observations. On fixed
paths, a step of 0.0025 instead of 0.025 removed all 35 disagreements with
the numerical replay across 1,680 rows. This diagnostic does not replan or
prove analytical accuracy. Recheck after rebuilding the map before selecting
a protocol. The 1,680 rows include repeated configurations.
[Predictions](../results/spatial7r/equal_pilot/fixed_path_predictions.csv)
and [timings](../results/spatial7r/equal_pilot/pruning_graphs.csv).

## 7R map refinement and recovery cover, 2026-12-21

[Design](../results/spatial7r/equal_refined/README.md) · [All methods and timings](../results/spatial7r/equal_refined/comparison.csv) · [Matched recoveries](../results/spatial7r/equal_refined/paired_recovery.csv)

Same pilot, center union alpha 1.2, k 100, GCS 100/150, pair 00. Hold
nominal domain and hull sampling policy constant. Only the fine-to-expanded
coverage comparison uses an identical sample denominator. Extending two
parents to four increased hits from 255 to 1,337 of 7,473 safe trace samples.
The incremental expansion took 59.03 s plus 1.92 s for combined validation.
One seed was lost at 0.04 inset and retained at 0.02. No collisions were
observed in 20,000 combined samples. This is a finite check.

| Variant | Success counts M1 to M4 out of 70 | M4 nominal rad | M4 successful recovery rad | Setup s | M4 prepared s |
|---|---|---:|---:|---:|---:|
| Step 0.025 | 33 / 27 / 27 / 53 | 0.6826 | 0.2556 | 3.90 | 6.39 |
| Step 0.0025 | 33 / 27 / 27 / 54 | 0.6853 | 0.2558 | 8.43 | 3.56 |
| Expanded, same fine paths | 41 / 35 / 35 / 56 | 0.6853 | 0.3181 | — | — |
| Expanded, replanned | 41 / 35 / 35 / 56 | 0.6579 | 0.7218 | 7.06 | 1.74 |

For M4 on fixed paths, the 54 prior successes kept identical mean length.
Two newly recoverable locks averaged 2.0004 rad. Replanning shortened
nominal length by 4.0% relative to the fine run but changed failure states.
Of 14 replanned M4 recoveries longer than 1 rad, 11 were matched by
progress and joint to previously successful cases. The remaining three
were newly successful. One prior success was lost. The final graph bound
gap was 3.70% above the 1% tolerance. No optimality claim. The gain over
M3 dropped from 27 to 21 recoveries as coverage increased. These are
single-scene observations. Each of the three new 280-row sets matched
its own map predictions. M2 and M3 returned the same paths.

## Equal-link 7R nested cover study, 2026-12-21

[Design and retries](../results/spatial7r/equal_coverage/README.md) · [Original runs](../results/spatial7r/equal_coverage/methods.csv) · [Diagnostic comparison](../results/spatial7r/equal_coverage/retry_methods.csv) · [Plot](../results/spatial7r/equal_coverage/coverage.pdf)

One fixed task and seed pair 00. Preserve the first two nominal parents,
the restricted nominal domain, step 0.0025, shared center union 1.2/100,
and both GCS stages 100/150. Add five recovery parents. Stop at the first
cover crossing each threshold, with no outcome-based selection. All fractions
use 7,473 safe trace samples. Each valid nominal plan supplies 70 locks.

| Actual coverage | Parents | Cumulative added design s | Setup s | Nodes / edges | M1 / M2 / M3 / M4 recoveries |
|---|---:|---:|---:|---:|---|
| 17.89% | 4 | 0 | 7.06 | 32 / 94 | 41 / 35 / 35 / 56 |
| 41.01% | 6 | 81.55 | 7.22 | 32 / 97 | 41 / 35 / 35 / 56 |
| 59.98% | 8 | 185.51 | 6.59 | 12 / 20 | 48 / 48* / 48* / 60 |
| 73.09% | 9 | 235.74 | 6.67 | 12 / 20 | 48 / 48* / 48* / 60 |

Starred results require a post-hoc numerical retry. Both original M2/M3
first stages rejected all nine rounded candidates at both upper levels.
Tighter MOSEK restriction tolerances (1e-9) restored M2/M3 and failed M1.
Use original successes and retry only on failure for this diagnostic.
Do not reinterpret failed nominal solves as zero recoveries. Freeze and
test this policy on new tasks before formal use. At the top two levels M4
returned only 5/6 stage paths and a second-stage gap of 1.94% against 1%
tolerance. The measured solutions are feasible, with no optimality proof.

[Fixed-state projections](../results/spatial7r/equal_coverage/fixed_predictions.csv)
showed 167/167/222/222 of the original 280 lock samples with covered goals,
of which 167/167/202/202 had connected goals. New coverage did not always
affect the relevant locked angles. The upper two nominal graphs were
identical. The 840 new replays agreed with the numerical predictions,
including the four retried plans. Repeated states and tasks are correlated.

[Long path diagnostics](../results/spatial7r/equal_coverage/long_paths.csv)
held the old cover fixed. All 14 M4 successes over 1 rad retained identical
lengths at 400/600 with both 24 and 256 IK starts. Each found one connected
goal and deviated at most 2.10% from its straight-line distance. Other
undiscovered roots remain possible. Long runs are excluded from main counts.

## Equal-link 7R independent local tasks | 2026-12-21

[Design](../results/spatial7r/equal_independent/design.json) and
[reproduction notes](../results/spatial7r/equal_independent/README.md).
Take the first five eligible seeds in order from 732161 through 732175.
Vary the start, full pose and sphere within a common local task family.
Check geometry and pairwise M2/M3/M4 weight differences before solving.
Retain ties and failed solves. Use equal 1/7 single-lock weights.

- IRIS-NP radius 0.24, up to three parents, 5,000 validation samples each.
  Trace 32 initial guesses and refine with step 0.0025. Clip nominal planning
  to the start/reference box plus 0.002 rad. Hull spacing is 0.044.
- Cap local boxes, nodes, edges and targets at 600, 160, 900 and 64.
  Use a common union of center-based paths, alpha 1.2, k=100, seed 0.
  Keep the full local parent cover for locked-joint recovery.
- Both nominal stages use 100 rounded paths and 150 trials, seeds 0/0.
  Epsilon is 0.01. After a failed nominal attempt only, retry once with
  restriction tolerances REL_GAP, PFEAS and DFEAS at 1e-9. Keep path
  checks unchanged and add retry time to the affected method.
- Replay 10 interior arc fractions times 7 joints with 24 IK starts and
  100/150 rounding. Measure lengths only on validated successes. The
  common subset matches scene, fraction and joint across the four paths.
  A separate diagnostic increases IK starts to 256 on predicted-positive
  failures only. It cannot change the primary results.

[Offline](../results/spatial7r/equal_independent/offline.csv),
[online](../results/spatial7r/equal_independent/online.csv) and
[aggregate](../results/spatial7r/equal_independent/aggregate.json).
Indices 0 through 4 all qualified. All 20 plans passed on the first attempt.
The retry policy was never exercised. The scenes yielded success counts
49/44/44/61, 39/35/36/53, 64/61/62/66, 62/62/63/63 and 54/53/53/58.

| Method | Recovered / 350 | Mean nominal rad | Mean successful recovery rad | Matched 252 rad | Mean prepared query s | Median lock response ms |
|---|---:|---:|---:|---:|---:|---:|
| M1 | 268 | 0.3806 | 0.2106 | 0.2034 | 3.027 | 127.5 |
| M2 | 255 | 0.4244 | 0.2221 | 0.2223 | 2.911 | 130.0 |
| M3 | 258 | 0.4281 | 0.2240 | 0.2225 | 2.633 | 126.8 |
| M4 | 301 | 0.4633 | 0.2358 | 0.2245 | 2.822 | 130.7 |

Mean IRIS build and validation took 13.90 and 0.97 s per scene. Task setup
took 5.71 s including 4.24 s for maps, plus 0.16 s pruning. M4 queries
ranged from 0.061 s on 6 nodes and 6 edges to 9.017 s on 83 nodes and
378 edges. Geometry varied too. The latter case had a 17.72% final-stage
relative gap. No claim of optimal selection. Primary sampled peak 571.2 MiB,
minimum available 44.74 GiB. No collision observed in 50,000 region samples.

M4 gained 9.43 percentage points over M1 at a 21.72% higher mean nominal
length and 10.35% higher matched mean recovery length. Only 3.90% to 6.20%
of safe trace samples were covered. Test higher coverage on these same
scenes before scaling. Keep fixed-state replay separate from replanning.

Predictions agreed on 1,396/1,400 trials. All four false positives occurred
on scene index 1, M4, joint 5, fractions 4/11 through 7/11 near 0.689008 rad.
At 256 IK starts none recovered. Refining four crossings per lock on traced
branches found no covered root. The smallest maximum parent inequality
residual was positive, about 3.03e-7 to 3.06e-7 in stored constraint units.
This suggests boundary approximation error. The four locks are correlated
and incomplete root discovery remains possible. See diagnostic.json and
witness.json. Do not replace the original labels.

## Paired 7R coverage and search follow-up | 2026-12-21

[Protocol](../results/spatial7r/equal_followup/README.md),
[offline](../results/spatial7r/equal_followup/offline.csv),
[online](../results/spatial7r/equal_followup/online.csv) and
[budget](../results/spatial7r/equal_followup/budget.csv).

Preserve all five tasks, including any ties. Add overlapping IRIS-NP parents
to reach at least 30% of each sampled safe trace. Actual coverage by scene
was 34.33%, 43.07%, 42.57%, 54.86% and 54.06%. The final 4/5/5/4/4 parents
passed 110,000 sampled checks with zero observed collisions. Use all parents
for recovery while retaining the original two for nominal partitioning.
New connected intervals can alter the partition even on this fixed domain.

With the 1,400 original failure states held fixed, M1 to M4 recovered
305/306/309/317 of 350 each. The M4 advantage over M1 fell from 33 to 12
locks. All predictions agreed with replay. This agreement is specific to
the sampled states and bounded solver.

On original scene index 1 only, raising M4 nominal rounding from 100/150
to 400/600 on the identical graph and hulls changed final gap from 17.72%
to 16.80%, cost from 0.050671 to 0.050275, length from 0.44113 to 0.43971
rad and recovery from 53 to 57 of 70. Query times were 9.02 and 13.52 s
under different machine loads. This single diagnostic supports sensitivity
to selection budget. Recovery was evaluated on the resulting new states.
Keep it separate from both the original and expanded-cover comparisons.

[Aggregate results](../results/spatial7r/equal_followup/aggregate.csv).
Expanded-cover replanning gave 55/55/56/64, 60/60/60/63, 64/65/66/66,
62/62/63/63 and 63/63/63/64 by scene. No retries or prediction mismatches.

| Method | Recovered / 350 | Nominal rad | Successful recovery rad | Matched 303 rad | Prepared query s |
|---|---:|---:|---:|---:|---:|
| M1 | 304 | 0.3805 | 0.3065 | 0.3065 | 0.239 |
| M2 | 305 | 0.4242 | 0.3630 | 0.3601 | 0.200 |
| M3 | 308 | 0.4278 | 0.3668 | 0.3609 | 0.202 |
| M4 | 320 | 0.4457 | 0.3655 | 0.3637 | 0.207 |

M4 beat M1 and M2 in all five scenes. Against M3 it won three and tied
two. The advantage over M1 was 4.57 percentage points. Nominal and matched
recovery means rose 17.14% and 18.67% vs M1. Fixed-state M4 averaged 0.2641
rad on 302 common successes, compared with 0.3637 after replanning on 303.
These subsets and configurations differ. M4 had 12 successful recoveries
over 1 rad on scene 0 and eight on scene 4 after replanning, max 3.26 rad.

Average additional expansion and validation were 76.46 and 2.20 s per
scene. Task setup averaged 5.05 s plus 0.07 s pruning. The retained graphs
had 14/7/8/10/8 nodes. The M4 median response was 139 ms. The workload
peaked at 1,208 MiB in simultaneous one-second samples and system available
memory stayed above 44.18 GiB. Load and graphs changed between runs.

## Expanded 7R long recovery audit | 2026-12-21

[Search budgets](../results/spatial7r/equal_followup/long_audit/budget.csv),
[trace intersections](../results/spatial7r/equal_followup/long_audit/trace.csv),
[paired lengths](../results/spatial7r/equal_followup/long_audit/paired.csv).
Freeze all 20 successful M4 recoveries over 1 rad after replanning. Hold
the failure configuration, joint, goal and expanded parents fixed. Retain
the primary counts. The following 60 additional attempts are diagnostics.

| GCS paths/trials | IK starts | Valid | Changed length | Median response s |
|---|---:|---:|---:|---:|
| 400/600 | 24 | 20 | 0 | 0.167 |
| 100/150 | 256 | 20 | 0 | 1.402 |
| 400/600 | 256 | 20 | 0 | 1.395 |

All endpoints, start and lock constraints passed, with sampled path checks
at 0.001 spacing. The maximum excess over the straight distance to the
nearest found connected root was 0.652% or less. Separately refine locked
angle crossings on the frozen full-pose branches at step 0.0025. Check
collision, membership and reachability in the six-dimensional slice graph.

| Scene index | Joint | Positions k/11 | Paths | Refined roots per lock | Connected per lock | Interpretation |
|---|---:|---|---:|---:|---:|---|
| 0 | 5 | 1–7 | 7 | 2 | 1 | Nearest found connected root 3.175–3.240 rad away |
| 0 | 7 | 6–10 | 5 | 2 | 1 | Recovery essentially straight |
| 4 | 3 | 1–8 | 8 | 4 | 2 | One closer colliding root per lock |

Every connected trace root matched a 256-start solver goal. No additional
closer collision-free root was found. Untraced branches and tangencies can
escape crossing detection. No global optimality claim follows.

On all 303 matched successes, median recovery lengths were 0.231/0.259/
0.259/0.258 rad and counts above 1 rad were 13/17/18/18. The three largest
M4 minus M1 differences accounted for 49.52% of the total signed difference.
All three occurred in scene 0, joint 5, k=5–7. M1 locked at 0.818–0.828 rad
and recovered in 0.248–0.447 rad. M4 locked at 0.838–0.849 rad and needed
3.196–3.212 rad. M2 and M3 also needed about 3.19 rad. Methods differ in
the states they visit. Keep these correlated observations in the means
and report scene-level results alongside event counts.

Run audit.py then trace.py in equal_followup/long_audit via the parent
run.sh with EQUAL7R_OUTPUT set to that directory. Run paired.py with Python.
The audit sampled peak was 135.3 MiB and minimum available was 45.4 GiB.

## Equal-link 7R formal cohort | 2026-12-22

[Design](../results/spatial7r/equal_formal20/design.json),
[reproduction](../results/spatial7r/equal_formal20/README.md) and
[intake](../results/spatial7r/equal_formal20/intake.csv).
Start at seed 733000, independent of the pilot seeds. Retain the first 20
eligible small full-pose corridor scenes in index order. Each uses a single
sphere near a goal branch extremum. Restrict nominal partitioning to the
initial parents and a 0.002 rad padded start/reference box. Expand IRIS-NP
to at least 30% of sampled safe goal configurations before screening. All
parents inform recovery. Sample 5,000 configurations per final parent.
The expansion target measures goal trace coverage, not free-space volume.

Trace from 32 initial guesses with refinement step 0.0025. Use center union
pruning with alpha 1.2, k=100, seed 0 and caps of 600 boxes, 160 nodes, 900
edges and 64 hull targets. Require reachable targets and pairwise distinct
M2/M3/M4 weight vectors on the shared pruned graph. Retain outcome ties.
Nominal seeds 0/0, epsilon 0.01, MOSEK primal, 100 paths and 150 attempts,
with one failure-only restriction-tolerance retry. Recovery uses 24 IK starts
and 100/150. Replay k/11 for k=1 to 10 and every joint with weight 1/7.
Resample entire scenes for exploratory paired intervals. The same scene's
70 locks are correlated. No pilot or diagnostic outcomes enter the totals.

### Formal results

[Balanced comparison](../results/spatial7r/equal_formal20/balanced.csv),
[scene counts](../results/spatial7r/equal_formal20/scenes.csv),
[all plans](../results/spatial7r/equal_formal20/online.csv),
[offline costs](../results/spatial7r/equal_formal20/offline.csv).
Index 3 exceeded the 160-node cap with 168 nodes before solving. Retain
indices 0–2 and 4–20. Of 80 nominal plans, 79 passed. M1 failed on index 2
at the first relaxation on both attempts. The retry changed only the
restriction settings. Keep the missing path out of recovery denominators.

| Method | All available locks | Balanced 19 scenes | Rate | Mean nominal rad | Matched mean / median rad | Mean prepared query s |
|---|---:|---:|---:|---:|---:|---:|
| M1 | 1073/1330 | 1073/1330 | 80.68% | 0.3770 | 0.3795 / 0.2270 | 0.703 |
| M2 | 1166/1400 | 1106/1330 | 83.16% | 0.4298 | 0.4319 / 0.2544 | 0.663 |
| M3 | 1166/1400 | 1106/1330 | 83.16% | 0.4404 | 0.4402 / 0.2556 | 0.656 |
| M4 | 1263/1400 | 1199/1330 | 90.15% | 0.4668 | 0.4456 / 0.2617 | 0.688 |

All columns after the available-lock totals use the same 19 complete
scenes. Recovery lengths use 1,048 matched successes. M4 beat M1 on all
19 scenes and beat M2 and M3 on 18 with one tie each. The mean gains and
exploratory 95% scene bootstrap intervals in percentage points were +9.47
[7.07, 12.03], +6.99 [4.66, 9.47] and +6.99 [4.59, 9.62]. With all 20
available pairs against M2 and M3 each result was 19 wins and one tie.
M4 mean nominal length rose 23.82% and matched mean recovery length rose
17.41% vs M1. No acceptability threshold was defined. M2 and M3 had equal
overall counts but different labels on 10 locks and different counts on
three scenes. The design supports an advantage on this selected family,
without establishing optimality or performance on arbitrary tasks.

Mean safe trace coverage reached 40.35% (31.47–65.23%). No collision was
observed in 400,000 final region samples. Mean initial IRIS build and
validation took 15.71 and 1.08 s. The expansion stage wall time of 96.34 s
included intake (90.37 s) and validation (2.09 s). Setup and pruning took
5.30 and 0.11 s. Prepared M4 query mean over all 20 was 0.659 s, median
lock response 150 ms. Concurrent main batch wall time was 357 s. Sampled
main peak 2,327 MiB and minimum system available 43.24 GiB.

[Solver sensitivity](../results/spatial7r/equal_formal20/sensitivity.json).
With the same graph and targets, dual form solved M1 on index 2 and gave
60/70, yielding 1133/1400 in a separate sensitivity calculation. On primary
locks, 5,529/5,530 connected predictions agreed with replay. The sole missed
recovery (M1, index 20, fraction 7/11, joint 3) succeeded when IK starts
rose from 24 to 256. These 71 diagnostic attempts do not replace primary
results. Agreement is relative to a finite solver budget.


## Cross-robot paper tables | 2026-12-22

[Report](../results/comparison/README.md) · [Figure](../results/comparison/comparison.pdf) ·
[Paired scene intervals](../results/comparison/paired.csv) ·
[Timing scopes](../results/comparison/timing.csv) · [Joint counts](../results/comparison/joints.csv).

All 69 complete tasks contribute to their own cohort, with 12,120 lock
evaluations across four methods. Use 3R slice_success before grid fallback,
both 4R formal batches and the 19 complete 7R scenes. Use common successful
events for length comparisons. The summary retains the 3R original analysis
separately. Recompute 20,000 paired scene draws with NumPy seed 20261221 for
each cohort. The separate 7R report retains its own seed and 20-task timings.
The balanced 7R cover time uses initial generation plus its validation plus
the complete expansion wall time. Do not add expansion validation again.

The 4R nominal penalty vs M1 was 50.00% by ratio of means and 42.20% by
median scene ratio. Keep path selection sensitivity separate from recovery
coverage. An additional fixed-budget 4R study would be needed to establish
a chosen length bound. The comparison introduces no new planner outcomes.

## Planar 3R small-offset sensitivity | 2026-12-22

[Protocol and results](../results/planar3r/epsilon_small/README.md) ·
[Paired summary](../results/planar3r/epsilon_small/summary.csv) ·
[Fixed pool](../results/planar3r/epsilon_small/pool.csv).

Hold the 30 D12 maps and seed pair 00 fixed. Nominal caps 100/150 per
stage, IRIS-only recovery 200/300. Reuse original 0.01 slice scores.
At offsets 1e-2 through 1e-6 in descending order, recoveries were
604/597/596/606/614 of 900, nominal means 6.810/6.457/6.506/6.508/7.007
rad. All plans passed. The 1e-6 gain was 1.11 pp with a paired scene
interval of [−1.89, 4.33]. Fixed-pool rescoring yielded 623/624/624/625/625.
Do not replace primary scores with this post-hoc selection. The run reused
all covers and rebuilt shared geometry in memory. Ten workers vs five on
the archived baseline preclude a controlled timing claim. See the study
README for timing and length details.
