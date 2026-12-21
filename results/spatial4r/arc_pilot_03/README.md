# Spatial 4R path scoring pilot, 21 December 2026

[Protocol](protocol.json) · [Old candidate scores](previous_candidates.csv) · [New candidate scores](new_candidates.csv) · [New choices](new_choices.csv)

## Design

Tasks 0–3 reuse the previous expanded-cover pilot. Tasks 4–7 use new
starts, goals and sphere positions. Tasks 4 and 5 perturb the midpoint
layout. Tasks 6 and 7 perturb the goal-obstruction diagnostic. These are
four nearby variations, too few to establish a general ranking.
Each task uses the same four candidate paths for all scoring rules.
All four paths come from the existing M1–M4 two-stage solver. Candidate
generation, IK budget, equal joint-lock probabilities and direct fallback
follow [pilot 02](../np_pilot_02/README.md).

The selector reads geometry and nominal paths only. It writes and hashes
its choices before fault replay. It uses 100 equally spaced arc midpoints
per path, with one vote per predicted recoverable joint at each point.
Scores range from 0 to 400. Ties prefer shorter paths, then M1–M4 order.

- **Arc connected** maximizes predicted connected-slice votes. This is
  the primary alternative.
- **Weighted cost** minimizes the original M4 cost recomputed along each
  candidate's region sequence. This controls for the expanded candidate pool.
- **Normalized cost** divides that cost by path length before ranking.
- **Arc safe** counts joints with a predicted collision-free IK goal,
  ignoring slice connectivity. It is a secondary comparison because the
  direct fallback can recover outside IRIS coverage.

All candidates are tested at fractions 1/11 through 10/11, then at 0.05,
0.15, …, 0.95. The two grids are disjoint from the scoring points. They
reuse the same paths, so report them separately. Original-grid outcomes for
tasks 0–3 come from the validated previous archive. All other outcomes were
computed in this run. Every successful trajectory was checked for collision,
locked angle, start and endpoint. Candidate selection uses no replay label.
A finite IK search can miss a feasible recovery.

The M4 objective integrates a conditional reliability cost over path length
using the route's assigned cells. The arc method instead counts recoverable
joints at sampled points, taking the union over all containing parents.
Division by length alone does not implement that score. Approximate GCS
rounding can return a path with higher weighted cost than a candidate
generated for another objective.

## Offline results

[New covers](new_offline.csv) · [Previous covers](previous_offline.csv)

New cover construction and expansion averaged 99.48 s per task.
863/1,047 sampled safe goal configurations were covered (82.43%).
This measures the sampled design curve only. All new covers passed the
sampling checks. Shared task geometry averaged 4.38 s and is counted once
in first-query times. The two midpoint tasks had identical M2/M3 weighted
graphs. The two obstruction tasks separated those objectives.

## Online results on four new tasks

[Counts](new_summary.json) · [Per-task choices](new_choices.csv)

All 16 nominal plans passed. Both lock grids use 160 trials per rule.
Totals include certified direct recovery on slice coverage failures.
Times are mean seconds per task, with the prepared graph already available.
The four rerankers are alternative uses of the same pool. Each is charged
the full sequential generation time, including the identical M2/M3 solves.

| Rule | Slice A | Total A | Slice B | Total B | Length (rad) | Prepared (s) | With setup (s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| M1 length | 56 | 77 | 58 | 79 | 0.955 | 7.76 | 12.14 |
| M2 kinematic | 70 | 102 | 71 | 102 | 1.136 | 6.04 | 10.42 |
| M3 collision | 84 | 114 | 85 | 112 | 1.446 | 6.11 | 10.50 |
| M4 connected | 87 | 99 | 89 | 99 | 1.151 | 6.52 | 10.90 |
| Weighted cost | 89 | 101 | 91 | 101 | 1.109 | 26.42 | 30.81 |
| Normalized cost | 91 | 109 | 94 | 108 | 1.179 | 26.42 | 30.81 |
| Arc connected | 91 | 109 | 94 | 108 | 1.178 | 26.42 | 30.81 |
| Arc safe | 84 | 114 | 85 | 112 | 1.446 | 26.42 | 30.81 |

Grid A uses elevenths. Grid B uses shifted tenths. Arc connected gained
10 and 9 successes over M4, or 8 and 7 over weighted cost in the same
pool. Its total matched normalized cost on both grids. The two rules
selected different candidates on task 5 with the same outcome. Scoring
four paths took about 0.70 ms once candidates and interval masks were
available. The cost is dominated by four nominal solves.

The primary score targets slice recovery. On task 6, M4 had 23 slice
successes against M3's 16 on grid A. Direct fallback added 4 and 16
respectively, reversing the ranking. Over all four tasks, arc connected
had 7 more slice successes than M3 and 5 fewer final successes on grid A.
Its paths averaged 18.5% shorter. Arc safe reproduced M3's final counts.
The study does not justify replacing M4 with a four-solve selector.
Next, evaluate whether a single search can expose diverse candidates
and whether explicit direct-recovery predictions improve final outcomes.

## Exploratory replay and checks

[Old results](previous_summary.json) · [Old choices](previous_choices.csv)

Across the four previous tasks, totals on grids A/B were 96/96 for M4,
99/100 for weighted cost, 103/102 for arc connected and 105/104 for arc
safe. This includes one obstruction diagnostic. The new group includes
two, so avoid interpreting cross-group differences as an improvement.
Each group uses only four tasks. Counts across rules reuse candidate
outcomes. Altogether 2,560 candidate locks were checked, including 640
archived trials and 1,920 new trials. All 59 focused tests passed.

## Reproduction

Use the licensed workstation environment and retain the previous pilot.
The following sequential run limits contention. Each service uses a 12 GiB
cap, disables new swap and stops its worker below 12 GiB available RAM.
The recorded parallel run had at least 43.3 GiB available in monitor logs.
A fresh run can change rounded routes and timings.

```bash
set -e
source ~/.venvs/planar3r-drake/activate-planar3r.sh
out=results/spatial4r/arc_pilot_repeat
mkdir "$out"
cp results/spatial4r/arc_pilot_03/{protocol.json,run.sh,prepare.sh,score.sh} "$out/"
run_step() {
  systemd-run --user --pipe --wait --collect --working-directory="$PWD" \
    -p MemoryHigh=8G -p MemoryMax=12G -p MemorySwapMax=0 -p Nice=5 \
    /bin/bash -c 'source ~/.venvs/planar3r-drake/activate-planar3r.sh && bash "$@"' _ "$@"
}
for i in 0 1 2 3 4 5 6 7; do
  if (( i >= 4 )); then run_step "$out/prepare.sh" "$i"; fi
  run_step "$out/score.sh" "$i" --legacy-direct
done
run_step "$out/run.sh" summary scripts.summarize_spatial4R_arc "$out"
```
