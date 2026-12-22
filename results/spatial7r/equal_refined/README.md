# Equal-link 7R map resolution and coverage

On a compact checkout, first run `python3 scripts/experiment_records.py --restore`
from the project root before using individual run or replay scripts.

This is a one-task, one-seed sensitivity check. Compare the rows of
[comparison.csv](comparison.csv) within methods. All plans use the pilot
task, a 0.002 rad nominal corridor pad, shared center pruning (alpha 1.2,
100 attempts per objective per target), GCS 100/150 in both stages, pair
00, epsilon 0.01, equal single-lock probabilities and 24 locked IK starts.
Each method uses 10 arc positions times seven locks. No fallback.

- Coarse is the existing equal_pilot/centers_1.2_100 result.
- Fine retraces the same branch seeds at 0.0025 rad for the three masks.
  Keep the original target envelope construction, spacing and refinement.
  The map changes can alter target-region intersections and the pruned graph.
- Fixed replays the fine waypoints at exactly the same failure configurations
  with the expanded recovery cover. The stored graph, cost and length refer
  to the prior fine plan. No new nominal solve took place.
- Expanded recomputes all masks and replans on the original two nominal
  parents using the expanded cover for connected recovery predictions.
  Only recovery may use the two new parents. Compare coverage using the
  same 7,473 fine trace samples in fine and expanded.

For a fresh run, copy this directory's drivers and the two protocol and
pruning JSON pairs into a fresh sibling directory. Populate fine/raw.npz
and fine/check.json from the original pilot. From the repository root use
the following commands, setting b to that new directory.

```bash
d=results/spatial7r/equal_pilot
bash "$b/run.sh" fine
EQUAL7R_OUTPUT="$b/expanded" bash "$d/run.sh" "$b/expand.py"
bash "$b/run.sh" expanded
bash "$b/fixed.sh"
python3 "$b/compare.py"
```

The first extra seed had face clearance 0.03813. A 0.04 inset dropped it.
The initial attempt stopped before planning. The retry reused the exact
inflation, screening 0.04, 0.02 and 0.01 in order. The accepted margins
were 0.02 and 0.04. Each new parent had to contain its seed, overlap a
prior parent, add covered goals and pass 5,000 independent collision
samples. The combined cover was checked again using 20,000 samples.
These are finite checks. The recorded incremental expansion time includes
the reused inflation and excludes initial failed-run overhead. Final
combined validation is timed separately. Setup includes map computation.
The measured cgroup peak uses one-second samples. Quantities gap1 and
gap2 are relative solver bound gaps on the respective supplied graphs.
Neither certifies a globally optimal continuous path.
