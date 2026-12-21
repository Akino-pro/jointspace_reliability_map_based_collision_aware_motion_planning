# Spatial 4R IRIS-NP pilot, 21 December 2026

Three closely related midpoint-sphere tasks (0–2) were run first. A separate
diagnostic task (3) reuses task 0 endpoints with a sphere near a goal-curve
extremum. Its placement was chosen after observing identical M2 and M3
weights in the first three tasks. Keep these populations separate.
This is a feasibility and failure analysis pilot. No 30-task claim is made.

## Offline

[Initial tasks](pilot_offline.csv) · [Diagnostic](diagnostic_offline.csv)

The ftwmax arm uses four angles in a nonperiodic chart, XYZ goals, DH
capsules and external spheres. Self-collision and physical limits are
excluded. Each task used the saved corridor seeds or perturbed versions,
0.9 rad local inflation bounds, at most six IRIS-NP regions and a 0.04 rad
inset capped by half the start slack. This small local cover differs from
the adaptive D12 covers in 3R.

Tasks 0–2 each produced three parents. Mean generation was 46.27 s plus
1.26 s for inset and screening. Task 3 produced two parents in 57.58 s
plus 0.83 s for screening. All 55,000 hit-and-run samples and 239 vertices
passed. Each task also used 20,000 global and 20,000 local uniform draws.
No sampled collision was accepted. Mean free-space coverage for tasks 0–2
was 0.99% in the full chart and 41.09% in the axis-aligned seed box expanded
by 0.9 rad per axis. Task 3 reached 0.79% and 30.40% respectively. Sampling
does not certify the full cover.

The common refinement uses kinematic projection (M2), safe goal projection
(M3) and projected connectivity through parent intersections (M4). Each
joint fails with probability 1/4. Conditional reliability uses four 0.75
inputs. M1 has unit weights. Other weights are 0.01 + 1 − R.
For each task, 12 fresh covered configurations were tested at all four
locks. M2/M3/M4 agreed with numerical slice recovery on 123/123/144 of
144 locks in tasks 0–2 and 35/36/48 of 48 in task 3. These tests measure
agreement with the same restricted cover. They do not establish reachability
outside it. The rows are correlated and finite IK search can miss roots.

## Online

[Task results](pilot_online.csv) · [Summary](pilot_summary.json) · [Diagnostic](diagnostic_online.csv)

The first task initially passed M1 only. For M2–M4, 100 restrictions per
method solved but the selected path failed the original geometry check.
See 0/nominal_initial.json. Repeating all four methods with tighter nominal
restriction tolerances (1e-9) passed the same checks. The shared relaxation
uses primal MOSEK, relative gap setting 1e-4, 2 threads, nominal preprocessing
off and 100 paths / 150 trials per stage. The 16 final nominal plans passed
independent segment checks. Rounding provides no global optimum guarantee.

Tasks 0–2 averaged 5.29 s for shared setup including 0.75 s for tracing
and 0.05 s for interval computation. Prepared time starts at weighting the
in-memory graph. It includes both nominal stages and the planner's checks.
Each path used ten arc fractions per joint. Recovery uses numerical IK
with 24 starts and unweighted 3D slice GCS. No 3D grid fallback is included.

| Method | Prepared mean (s) | With setup (s) | Mean length (rad) | Slice /120 | With direct check /120 |
|---|---:|---:|---:|---:|---:|
| M1 | 12.90 | 18.19 | 0.809 | 48 | 58 |
| M2 | 10.37 | 15.66 | 1.079 | 74 | 80 |
| M3 | 10.46 | 15.75 | 1.079 | 74 | 80 |
| M4 | 12.39 | 17.68 | 0.978 | 83 | 83 |

M4 median/P95 response was 55.37/69.20 ms across all 120 attempts.
Its per-joint successes were 6, 27, 20 and 30 of 30. M2 and M3 produced
identical weighted graphs in these three tasks. M4 gained only three
successes over M3 after the direct check. No robust ranking follows.

### Separate obstruction diagnostic

| Method | Slice /40 | Extra direct | With direct check /40 |
|---|---:|---:|---:|
| M1 | 0 | 16 | 16 |
| M2 | 5 | 20 | 25 |
| M3 | 4 | 25 | 29 |
| M4 | 8 | 8 | 16 |

M2 and M3 weights now differ. In all 81 coverage failures, every found
safe goal was outside the cover. A straight locked segment to a safe IK
goal passed independent checks in 69 cases. The ranking changed. The
direct column is a separate replay on existing IK solutions. Timing and
primary success counts exclude it. The segment check recursively bounds
motion from each midpoint with downstream DH reach and joint displacements.

### Checks and next experiment

[Checks](pilot_checks.csv) · [Diagnostic checks](diagnostic_checks.csv)

Across all tasks, increasing the initial IK budget to 256 on 344 unresolved
online cases and 106 unresolved audit cases yielded no further slice success.
Numerical failure remains inconclusive. Subdividing short goal-curve chords
near IRIS faces and reprojecting to IK corrected 14 false negatives on task 2
and 4 false positives on task 3 without new disagreements on these saved
states. This post-hoc replay did not replan. The 14 observations repeat
similar joint-2 angles on the identical M2/M3 paths.

Before increasing task count, include the same direct recovery option for
every method, evaluate adaptive goal coverage, incorporate face refinement
before replanning and preselect distinct obstacle types geometrically.
Retain the original small-cover results. The largest sampled single service
was 0.91 GiB or less and system available RAM stayed above 43 GiB in the
logged runs. The focused regression suite passed 52 tests.

## Reproduction

Use the licensed project environment and a fresh output folder. Copy run.sh
there. Run the following from the repository root for each index 0 through
3, with the last index treated as a separate diagnostic. The launcher checks
a 12 GiB service limit, monitors system memory every second and terminates
the worker below a 12 GiB available reserve. Use a fresh folder for each
new cover. Replay files support continuation with matching source hashes.

```bash
source ~/.venvs/planar3r-drake/activate-planar3r.sh
out=results/spatial4r/np_pilot_repeat
mkdir "$out"
cp results/spatial4r/np_pilot_01/run.sh "$out/"
run_pilot() {
  systemd-run --user --pipe --wait --collect --working-directory="$PWD" \
    -p MemoryHigh=8G -p MemoryMax=12G -p MemorySwapMax=0 -p Nice=5 \
    /bin/bash -c 'source ~/.venvs/planar3r-drake/activate-planar3r.sh && bash "$@"' _ "$out/run.sh" "$@"
}
set -e
for i in 0 1 2 3; do
  run_pilot cover$i scripts.spatial4R_pilot_cover "$out/$i" "$i"
  run_pilot coverage$i scripts.spatial4R_pilot_checks "$out/$i" coverage
  run_pilot solve$i scripts.spatial4R_pilot "$out/$i"
  for mode in audit online; do
    run_pilot "$mode$i" scripts.spatial4R_pilot_replay "$out/$i" "$mode"
    run_pilot "check$mode$i" scripts.spatial4R_pilot_checks "$out/$i" "$mode"
  done
  run_pilot boundary$i scripts.spatial4R_pilot_boundary "$out/$i"
done
run_pilot direct scripts.spatial4R_pilot_direct "$out"
python -B -m scripts.summarize_spatial4R_pilot "$out"
```
