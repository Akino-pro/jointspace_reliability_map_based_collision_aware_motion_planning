# Equal-link 7R formal comparison

On a compact checkout, first run `python3 scripts/experiment_records.py --restore`
from the project root before using individual run or replay scripts.

This cohort starts at seed 733000 and excludes all pilot cases. Before
planning, take the first 20 eligible indices in ascending order. Workers
may finish out of order. Outstanding candidates plus accepted cases never
exceed 20. A solver failure or a tie consumes its slot. Keep exclusions and
all eligible cases regardless of which method wins.

Use design.json, design.py and grow.py for the frozen geometry and budget
rules. The family contains a clear reference corridor and one sphere near a
joint extremum of a traced goal branch. The target of 30% refers to sampled
collision-free configurations on the traced full-pose goal manifold. It is
not volume coverage. Initial parents define the nominal domain. New parents
contribute to the map and recovery. Screen the expanded shared graph before
solving for at least one reachable target and pairwise weight differences
among M2/M3/M4. No pilot performance or recovery outcome enters this test.

## Analysis

Use all 70 locks per validated nominal path. Report any missing nominal
plans separately. Report recovery lengths on successes and on the matched
subset where all four methods succeeded at the same scene, path fraction
and joint. Their failure configurations may differ. Include long paths.
Compare scene-level recovery counts and report win/tie/loss totals. For
descriptive uncertainty resample whole scenes with replacement 20,000
times (seed 733100) and report percentile 95% intervals for the mean paired
recovery-rate difference. No multiple-comparison correction or independent
lock assumption. With 20 scenes interpret these as exploratory intervals
for the selected task family.

Run from the project root on the configured Linux host. The guarded runner
limits all workers together to 8 GiB, soft limit 6 GiB, no swap. Up to 16
scene workers run with at most three simultaneous nominal planning stages.
MOSEK and BLAS use one thread per process. Available memory is sampled every
second. Timings describe parallel throughput conditions. Initial construction,
target-dependent expansion, task setup and prepared query are separated.
Map time is included in setup. Stage wall times also include process startup.

```bash
f=results/spatial7r/equal_formal20
EQUAL7R_OUTPUT="$f" bash "$f/run.sh" "$f/batch.py"
python3 "$f/report.py"
```

The batch reuses equal_independent/build.py and plan.py, and equal_pilot/
replay.py and summary.py. Per-scene checkpoints support resuming. Keep
design.json unchanged. For a new study use a separate sibling directory.

## Compact transfer

Keep records.zip and records.sha256 with these scripts and top-level tables.
The archive includes raw regions, paths, all intake records, timings, logs
and the memory trace. From a synced checkout run
`python3 results/spatial7r/equal_formal20/package.py restore` before running
report.py. Restore checks the digest and refuses conflicting local changes.
After a completed run use the same command with `pack` to rebuild the
archive and verify every entry against the working files.

## Report definitions

- intake.csv includes excluded candidates. offline.csv separates initial
  IRIS construction and checks, expansion intake and final validation.
  grow_wall_s already includes expansion, final validation and trace setup.
- online.csv includes a row even for an invalid nominal plan. Such rows
  have zero attempted locks and cannot supply a recovery percentage.
  aggregate.json uses every available plan, with pairwise differences over
  shared scenes. balanced.csv uses only scenes with four valid paths. In
  that table each method has identical denominators, and matched recovery
  lengths use only the shared successful events. M4 self-comparison columns
  are identities. Intervals are expressed in percentage points.
- scenes.csv gives per-scene counts. joints.csv uses all available plans.
  M2_M3.csv compares pruned weights, geometry and binary outcomes. The
  maximum position difference compares configurations at the ten fractions.
- verify.py checks stored path lengths, arc interpolation, lock preservation
  and uniqueness of completed tasks. The original workers check collisions
  and full-pose residuals. Sample checks are not continuous certificates.
- dual.py repeats a specified scene with MOSEK dual form and replays only
  methods that failed in the primary table. Diagnostic results stay under
  diagnostic/ and never enter report.py. Example after restoring the archive

```bash
f=results/spatial7r/equal_formal20
mkdir -p "$f/diagnostic"
EQUAL7R_OUTPUT="$f/diagnostic" bash "$f/../equal_pilot/run.sh" "$f/dual.py" 2
```

After all 20 cases, run sensitivity.py to calculate the separate
counterfactual totals if the dual-form retry had been available for missing
plans. These extra trials are excluded from both primary and balanced CSVs.

The one predicted-positive failure was separately checked with audit.py
and 256 IK starts. Run through the same pilot guard with EQUAL7R_OUTPUT
pointing to the diagnostic directory. See diagnostic.json for the validated
path. This additional success does not enter the primary tables.
