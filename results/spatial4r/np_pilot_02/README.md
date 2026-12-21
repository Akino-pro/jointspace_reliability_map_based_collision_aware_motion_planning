# Spatial 4R goal coverage and recovery, 21 December 2026

This paired follow-up uses the same three related midpoint tasks (0–2)
and the separate obstruction diagnostic (3) as [pilot 01](../np_pilot_01/README.md).
The 16 replanned nominal paths passed independent segment checks. The
sample is too small for a method ranking. Keep task 3 separate.

## Offline

[Tasks 0–2](pilot_offline.csv) · [Diagnostic](diagnostic_offline.csv)

Two new IRIS-NP regions per task target uncovered collision-free goal
samples, favoring clusters near existing coverage. No failure labels enter
seed selection. Keep the original parents, apply the 0.04 rad inset to
additions, and check seed containment, parent intersection, 5,000 samples
per addition and every vertex. All eight additions passed 40,000 sample
and 206 vertex checks. Global and local screens repeated the prior 20,000
draws per domain and task with no observed accepted collision. Sampling
does not prove safety everywhere.

| Quantity | Tasks 0–2 before | Tasks 0–2 after | Task 3 before | Task 3 after |
|---|---:|---:|---:|---:|
| Parents per task | 3 | 5 | 2 | 4 |
| Covered safe goal samples | 270/809 | 706/809 | 45/248 | 192/248 |
| Mean global free-space coverage | 0.99% | 1.55% | 0.79% | 1.52% |
| Mean local free-space coverage | 41.09% | 44.75% | 30.40% | 33.93% |
| Mean construction and screen (s) | 47.53 | 94.77 | 58.41 | 117.79 |

Goal sample coverage is measured on the design curve. Mean construction
adds the recorded base time and new expansion (47.25 s on tasks 0–2,
59.38 s on task 3). Standalone coverage evaluation is excluded.
On 12 fresh covered configurations per task with all four locks, M2/M3/M4
agreed with numerical slice recovery on 144/144 each in tasks 0–2 and
43/48, 43/48 and 48/48 in task 3. These labels share the cover. The
sample allocation across parents changes with expansion.

## Online, frozen paths

[Paired locks](pilot_fixed.csv) · [Diagnostic locks](diagnostic_fixed.csv)

For all 640 original locks we verified the joint and interpolated failure
configuration. M4 interval predictions were recomputed after refining goal
curve crossings at parent faces. All four methods use the same certified
straight-line fallback when safe IK goals have no connected slice.
Timing includes any fallback invoked. Pilot 01 totals include its separate
direct replay, ensuring like-for-like recovery counts.

| Tasks | Slice before | Slice after | With fallback before | With fallback after |
|---|---:|---:|---:|---:|
| 0–2 | 279/480 | 301/480 | 301/480 | 301/480 |
| 3 | 17/160 | 28/160 | 86/160 | 86/160 |

All 33 new slice successes previously used fallback. No final outcome
changed. After expansion the map agreed with slice outcomes on all 640
frozen locks, including the 18 previously discrepant cases.

## Online, replanned paths

[Per task](pilot_online.csv) · [Summary](pilot_summary.json) · [Diagnostic](diagnostic_online.csv)

Mean setup was 3.83 s for tasks 0–2, including 0.79 s for tracing and
refinement and 0.08 s for interval calculation. Mean graph size dropped
from 209 nodes and 1,127 directed edges to 121 nodes and 597 directed
edges. New parents can change interval cuts. Timings include concurrent
workers and should be treated as descriptive.

| Method | Prepared (s) | With setup (s) | Length (rad) | Original final /120 | Replanned final /120 |
|---|---:|---:|---:|---:|---:|
| M1 | 6.70 | 10.52 | 0.839 | 58 | 70 |
| M2 | 6.55 | 10.38 | 0.954 | 80 | 77 |
| M3 | 6.73 | 10.56 | 0.954 | 80 | 77 |
| M4 | 5.61 | 9.43 | 0.953 | 83 | 73 |

M4 prepared queries previously averaged 12.39 s. Recovery median and P95
now measure 61.55 and 73.42 ms. M4 successes by joint changed from
6/27/20/30 to 8/26/9/30 out of 30 each. All 47 new M4 failures are
numerical IK misses. M2 and M3 still produce identical paths here.

| Diagnostic only | Original final /40 | New slice | New direct | New final /40 |
|---|---:|---:|---:|---:|
| M1 | 16 | 3 | 10 | 13 |
| M2 | 25 | 13 | 12 | 25 |
| M3 | 29 | 10 | 17 | 27 |
| M4 | 16 | 10 | 13 | 23 |

The map agreed with 639/640 new slice outcomes. On task 3, M1 joint 4
at 8/11 of path length recovered by direct fallback. A [256-start replay](mismatches_256.json)
also found a valid slice route missed at 24 starts. Separately, retesting
all 255 final failures at 256 starts yielded no additional slice success.
Numerical IK failure does not prove infeasibility.

**Conclusion.** Expansion improved goal coverage and reduced fallback use.
The lower M4 recovery count on tasks 0–2 followed replanning, particularly
for joint 3. A useful next comparison is to score candidate paths at common
arc fractions for predicted recoverability and verify the resulting choices
on new tasks before a formal batch. The current weighted integral and count
of successful lock trials measure different objectives.

## Reproduction

Run from the repository root with the original pilot available. The code
uses the original solver settings, two MOSEK threads per worker and
100 paths / 150 trials. Use a fresh output directory. Each worker checks
available memory once per second, with a 12 GiB reserve and a 12 GiB
service cap. Recorded minimum available memory was 43.4 GiB. All 55 focused
tests passed. The following sequential commands limit contention.

```bash
set -e
source ~/.venvs/planar3r-drake/activate-planar3r.sh
out=results/spatial4r/np_pilot_02_repeat
mkdir "$out"
cp results/spatial4r/np_pilot_02/{run.sh,after.sh,verify_mismatch.py} "$out/"
run_step() {
  systemd-run --user --pipe --wait --collect --working-directory="$PWD" \
    -p MemoryHigh=8G -p MemoryMax=12G -p MemorySwapMax=0 -p Nice=5 \
    /bin/bash -c 'source ~/.venvs/planar3r-drake/activate-planar3r.sh && bash "$@"' _ "$@"
}
for i in 0 1 2 3; do
  run_step "$out/run.sh" grow$i scripts.spatial4R_expand "$out/$i" "$i"
  run_step "$out/run.sh" coverage$i scripts.spatial4R_pilot_checks "$out/$i" coverage
  run_step "$out/after.sh" "$i" --legacy-direct
  run_step "$out/run.sh" retest$i scripts.spatial4R_pilot_checks "$out/$i" online
done
PYTHONPATH=. python -B "$out/verify_mismatch.py"
python -B -m scripts.summarize_spatial4R_expand "$out"
```
