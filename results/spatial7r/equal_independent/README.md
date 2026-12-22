# Equal-link 7R local-cover pilot

On a compact checkout, first run `python3 scripts/experiment_records.py --restore`
from the project root before using individual run or replay scripts.

Run `bash results/spatial7r/equal_independent/batch.sh` from the repository
root on the configured Linux host. It resumes completed stages. Run
`python3 results/spatial7r/equal_independent/report.py` to verify and rebuild
the tables from completed scenes. Keep the numbered directories, including
rejections. For a fresh run, copy the scripts and design into a new sibling
directory. The batch uses the guarded runner, replay and summary in
`../equal_pilot`. Only one instance may run at a time.

## Scope and selection

The seeds 732161 + index generate related local full-pose tasks around the
same equal-link arm reference. Each changes start, goal and a single sphere
near a joint extremum of a traced goal branch. The straight reference path
must pass a clearance check. This selects simple corridors and does not
represent arbitrary obstacles or long detours. Each seed allows ten geometry
attempts. See design.py and design.json for ranges and the frozen schedule.
The first five eligible tasks are retained even if solvers fail or tie.
The screen checks for a reachable target and pairwise differences somewhere
in the retained M2/M3/M4 node weights. Identical selected paths are allowed.

The small IRIS-NP cover uses up to three local seeds. Coverage is the fraction
of sampled collision-free goal configurations in any parent. It is sensitive
to branch discovery and sampling density. It does not estimate the fraction
of collision-free configuration space covered. Region validation is sampled.
Only nominal planning uses the clipped domain. Recovery uses the full local
cover. The shared graph digest uses unit weights. Per-method planner digests
also encode the objective and can differ.

## Reading the results

- intake.csv records eligibility and exclusions. Each protocol links to the
  design hash. Per-scene geometry, retained edges, solver diagnostics, raw
  regions, nominal trajectories and replay records remain available.
- offline.csv separates IRIS construction and validation from task-dependent
  setup and pruning. Setup already includes map time. A fresh start and goal
  require rebuilding the applicable task data. These measurements omit
  candidate generation, process startup and bookkeeping.
- online.csv reports each prepared nominal query including any conditional
  retry. Response time is the median over all attempted locks, including
  failures. Relative gap refers to the final solver stage. It cannot certify
  optimality on the original graph after pruning.
- aggregate.json pools valid replay trials. M1 through M4 correspond to
  length, kinematic, collision and connected. Nominal lengths are per plan.
  Recovery lengths include successful validated paths only. Common lengths
  match all four methods by scene, arc fraction k/11 and locked joint.
  Joint configurations may differ. The win counts compare successes per
  scene. The 70 locks per plan are correlated. FP and FN compare connected
  predictions to finite-budget replay, which may miss feasible recoveries.

After report.py, run audit.py and then witness.py through the same runner
with EQUAL7R_OUTPUT set to this directory. The first repeats mismatches
with 256 IK starts. The second refines sign crossings of the locked angle
on the traced branches with that joint fixed. The maximum inequality
residual uses the saved A and b without row normalization. It is not a
distance. Missed branches, tangencies or additional roots remain possible.
Neither diagnostic changes the main counts.
