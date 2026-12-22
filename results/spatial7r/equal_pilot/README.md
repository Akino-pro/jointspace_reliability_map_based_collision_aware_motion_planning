# Equal-link 7R pilot

On a compact checkout, first run `python3 scripts/experiment_records.py --restore`
from the project root before using individual run or replay scripts.

Use the reference model by default and call select_robot("equal") before
building any equal-link scene. All seven standard DH a values are 1 m,
all d are zero, with alternating +90/-90 degrees and final twist zero.
Reliabilities are 6/7, giving equal conditional single-lock probabilities.
The benchmark uses full pose, no self-collision and no physical joint stops.
This short pilot uses one seed pair (0,0) and no representative pruning.

Run from the repository root in a fresh sibling directory containing the
Python scripts and run.sh. Use bash "$d/run.sh" "$d/build.py", then the
same wrapper with plan.py --solve, replay.py, boundary.py and summary.py.
The wrapper requires the local project environment and systemd user session.
Each job runs serially with an 8 GiB ceiling, 6 GiB soft limit, no swap,
24 GiB minimum available to start and 16 GiB stop threshold.

The full input required 175000 candidate boxes before parent bounds,
5184 after bounds. The preflight stopped before allocating that graph.
For planning only, intersect both parents with a box spanning start and
reference angles padded by 0.002 rad on each side. This heuristic excludes
possible detours. Predict and recover on both original parents. Geometry
has 64 nodes, 352 edges and two target sets. M2 and M3 found identical
paths. The graph uses a common 100/150 per stage budget and one MOSEK thread.
The pilot is unsuitable for general performance claims.

See check.json, geometry.json, summary.json and boundary.json. The cover
includes only 27 of 749 safe trace samples. Of 280 path locks, 273
predictions matched the 24-start numerical planner. The seven mismatches
were joint 5 on M4. Changing trace spacing from 0.025 to 0.0025 on the
same branches corrected those predictions on fixed paths. A 256-start
IK retry still gave no connected goal. No plans were reselected.

Historical pruning alternatives are documented in the parent directory's
current_60cm90deg_all_methods_20261030.md. They apply after adjacency
construction. Preserve a common graph for M1-M4 in future experiments.

## Paired pruning sensitivity study

The original pilot above is the unpruned control within the same nominal
corridor. All five additional runs reuse the two original IRIS regions.
See [settings](pruning_protocol.json), [graph timings](pruning_graphs.csv)
and [per-method outcomes](pruning_metrics.csv). The [experiment ledger](../../../docs/PLANNING_PARAMETER_LOG.md)
distinguishes representative sampling from GCS rounding and recovery IK.

For each setting, prune independently for each of the four objectives
and take the union of directed transitions in the original graph indices.
Remap all targets once. Each method then solves on that same union. The
union can recombine transitions. This heuristic can lose a useful route.
The control itself is restricted by the nominal domain. The shared union
uses all four objectives, so its construction time applies to this experiment
and does not measure standalone deployment of any single method.

Run sweep.sh, replay_sweep.sh and compare.py in order from the repository
root, passing the full relative path to each script. For a fresh measurement,
use a fresh copy of this folder with no variant subdirectories. Preserve
the baseline JSON, raw.npz and all drivers. The scripts use the existing
user systemd guard. Each solve, then each replay, runs in its own process.
The solved markers prevent accidental reruns. Recovery is checkpointed
after each of the ten positions. Each variant freezes its own pruning.json,
retained.json, geometry.json, nominal.json, recovery.json and memory.csv.

Cover build and validation are reused measurements. Setup includes map
time. Pruning includes representative construction, including four uncached
SLP builds where applicable. Prepared query times exclude these shared costs.
The four-query total plus pruning excludes setup and fault replay. Peak
memory is the maximum of one-second cgroup samples, not exact process RSS.
The baseline trace also includes pilot checks. The graph and target hashes
before pruning must match the control. Remapped indices change hashes after
pruning. Actual trial counts are unavailable. Stage counts are distinct
returned GCS paths. Successful representative attempts can repeat a route.

All rows describe the same single task with the coarse trace, including
its known boundary errors. Identical M2/M3 paths and ties are retained.
Do not count different settings as independent tasks or combine them with
the 3R and 4R formal cohorts.

Run fine_check.py through the wrapper after replaying all settings, directing
EQUAL7R_OUTPUT to a separate existing scratch directory for its memory trace.
The diagnostic regenerates [fixed path predictions](fixed_path_predictions.csv)
on the same branch seeds with step 0.0025 as well as the original 0.025.
It preserves nominal and recovery plans. See the experiment ledger for the
six-row summary.
