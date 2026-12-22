# Nested recovery covers on the equal-link 7R pilot

On a compact checkout, first run `python3 scripts/experiment_records.py --restore`
from the project root before using individual run or replay scripts.

This is a within-task sensitivity analysis. The starting cover is
../equal_refined/expanded. Reuse the first two parents and the original
padded joint box for nominal planning. All parents contribute to the
connected recovery mask and post-failure search. Expanding coverage can
therefore change the common refinement, the pruned graph and the selected
paths. Equal arc positions are not necessarily equal joint configurations.
These runs are neither independent scenes nor a fixed-path intervention.

## Selection and computation

The intake driver never reads recovery labels or nominal solutions. It
retraces both frozen branches at 0.0025 and uses the same 7,473 safe samples
throughout. Coverage means the fraction in any stored parent, not free
configuration volume or feasible recovery probability. Starting from 1,337
hits, add one IRIS-NP parent at a time. Save the first nested cover reaching
each threshold (30%, 50%, 70%). Report the measured percentages. A new
parent can cross a threshold by a large margin. The index of each selected
seed, point, inflation radius, margin, checks, time and outcome are in
intake.json. Candidates must overlap an existing region, contain the seed,
add safe samples and pass 5,000 independent random collision checks. Each
saved cover undergoes a further 5,000 checks per region. These tests cannot
certify the entire continuous region.

Use all four objectives with epsilon 0.01, center pruning alpha 1.2, 100
representative trials per target and objective, one union of directed edges.
Both GCS stages use seed 0 with 100/150 caps. Each plan receives ten locks
per joint, 24 IK starts and GCS 100/150 with no external fallback. The
model is full pose with one equally probable failed joint. The shared
settings are checked against the control before reporting.

## Files and reproduction

From the repository root, set c to a fresh sibling folder containing the
drivers and d to results/spatial7r/equal_pilot. Restore the original pilot
and refined inputs first. Run serially in the licensed environment.

```bash
EQUAL7R_OUTPUT="$c" bash "$d/run.sh" "$c/grow.py"
EQUAL7R_OUTPUT="$c" bash "$d/run.sh" "$c/long_paths.py"
bash "$c/online.sh"
EQUAL7R_OUTPUT="$c" bash "$d/run.sh" "$c/report.py"
```

The memory wrapper caps the working group at 8 GiB with swap disabled.
It checks available memory once per second. Use graph.csv for cumulative
additional cover design time, combined validation, setup (including map),
pruning, and prepared query totals. The control used an existing four-parent
cover. Separate design times exclude shared initialization and combined
validation. The memory.csv in this folder covers offline work and diagnostics.
Per-stage memory traces record planning and lock tests. methods.csv uses
successful-only recovery lengths and a separate common-success subset at
each coverage level. Individual denominators may change across levels.

The separate long_paths.csv retests every successful M4 recovery longer
than 1 rad on the original four-parent control. Hold its failure state and
IRIS graph inputs fixed. Increase rounding caps to 400/600 at 24 IK starts,
then use 256 starts with the higher rounding caps. Direct distance is the
shortest Euclidean displacement to a discovered connected goal. It does
not bound paths to undiscovered roots. Keep retries separate from the main
results.

## Numerical diagnostics and reporting

The two larger covers produced identical 12-node nominal graphs. For M2
and M3 the default first-stage solve found nine rounded restrictions each,
but the candidate validator rejected all nine. Retain both failed attempts
in the primary records. An exploratory rerun applies 1e-9 MOSEK feasibility
and relative gap tolerances to rounded restrictions for all objectives,
leaving path checks unchanged. M1 failed under that diagnostic setting.
The original retry.sh stopped on that failed assertion at level 50.

Use fallback.sh after the original online.sh to reproduce the separate
diagnostic. It keeps original successes and selects a tightened solution
only if the default solve failed, before any new recovery observations.
It verifies graph and target hashes, carries forward the unchanged replay
rows by hash and computes the missing ones. This is a numerical retry,
with no recovery outside IRIS. Query times include both calls on retries.
The four-query totals exclude diagnostic calls for already successful
methods and repeated graph preparation. Per-level memory rows include
the retry. No level is an independent scene.

Run report.py to write graph.csv and methods.csv, then pass --fallback for
retry_graph.csv and retry_methods.csv. A blank rate indicates no valid
nominal path. Use the wrapper for figure.py and lock_audit.py. The latter
applies the masks to the original 280 lock states and reports which have
a covered goal at the locked angle and which have a connected one. These
are predictions on frozen states, separate from the replanned path tests.
