# Equal-link 4R coverage and solver diagnostics

Exploratory follow-up to [equal_02](../equal_02/README.md) on the same four tasks.
Joint lock probabilities are 1/4 each. Each nominal trajectory has ten interior
arc fractions per joint. All recoveries stay inside IRIS-NP. All runs keep the
M4 objective and epsilon 0.01. Task numbers in the files start at zero.

## Experimental controls

* Original graph, 100/150 versus 1000/1500 rounded paths/trials per stage.
  Geometry and target hashes match. The larger budget includes five already
  computed matched queries from equal_02. All 16 paths were replayed at
  the same post-failure budget (100/150, 24 IK starts). Query time excludes
  setup. Timings include machine load and parallelism effects.
* Fixed trajectories, original versus augmented IRIS cover. Paired locks
  preserve method, configuration, joint and arc fraction. Only the recovery
  cover changes. Both original budgets were tested.
* Augmented cover, fresh nominal planning at 100/150. This measures a combined
  effect of coverage, changed reliability scores, changed graph and path
  selection. The high-budget condition was subsequently completed too.
* On the original graph, score.py evaluates each nominal route with M4's
  weights using the stored segment assignments. It reproduces each path's
  native cost first. This is a feasible alternative check for the whole
  planning pipeline. The final-stage endpoint may differ. No observed
  recovery labels are used for selection and no baseline results are replaced.

## Offline design

For each original parent, draw 32 independent interior configurations. Fix
one coordinate to a safe covered goal sample's angle. For disconnected
pairs identified via propagated intervals, try the midpoint of the closest
pair in the infinity norm. No scored path locks enter this design.
Retain the old parents. Apply the same 0.04 inset, overlap test, 5,000
random samples and vertex checks to each new parent, then screen the full
cover with the original global and local probes. These are finite checks.

Tasks 0 and 3 gained direct bridges. Task 1's bridge lost its seed after
insetting, so a safe goal seed was used. Both initial candidates for task 2
lost their seed. We checked the inset bridge directly and retained it after
verifying it connected the intended design pair and passed safety checks.
This exploratory exception is recorded in cover.json. The goal candidate
was discarded. The raw files and failed trial logs are preserved.
The additional_s field measures the final execution only. Include the
earlier IRIS generation attempts when estimating offline cost.

## Online solver diagnosis

| Original graph | M1 | M2 | M3 | M4 | M4 length | M4 query |
|---|---:|---:|---:|---:|---:|---:|
| 100/150 | 56 | 72 | 84 | 95 | 1.760 rad | 9.75 s |
| 1000/1500 | 46 | 76 | 84 | 103 | 1.189 rad | 25.83 s |

Counts are out of 160 per method. M4 changed from 26,21,33,15 to
26,27,26,24 per 40. High-budget M3 had 26,26,19,13. High-budget M1
averaged 0.815 rad, so M4's mean was still 45.9% longer. M4 stage-two
relative gaps versus relaxation bounds remained 34–86%. These bounds
apply to the supplied fixed targets and cannot certify global optimality.

Task 1 provides direct evidence of missed alternatives. Low-budget M3
scored 0.20584 under M4 and recovered 26/40, compared with M4's 0.26892
and 21/40. Higher-budget M4 achieved 0.20625 and 27/40. On task 2 the
M4 cost decreased from 0.46922 to 0.33084 while recovery fell from 33/40
to 26/40. The objective also accounts for length. Cost and sampled lock
success can rank paths differently.

## Fixed-path replay

Safe goal sample coverage rose from 866/952 (90.97%) to 897/952
(94.22%). Mean local free-space coverage rose from 35.63% to 39.91%.
Generating the six proposed regions, including rejected attempts, took
163.8 s summed across jobs, excluding selection and screening. Four
additional regions were accepted, one per task.

| Original path budget | M1 | M2 | M3 | M4 |
|---|---:|---:|---:|---:|
| 100/150 before | 56 | 72 | 84 | 95 |
| 100/150 after | 68 | 83 | 89 | 97 |
| 1000/1500 before | 46 | 76 | 84 | 103 |
| 1000/1500 after | 59 | 88 | 95 | 106 |

There were no lost successes among these 1,280 paired locks. M4's
fixed-path gain was 2/160 or 3/160, compared with 8/160 from changing
nominal solver budget on the original graph. Baselines benefited from
expansion as well. In particular M4's high-budget lead over M3 narrowed
from 19 to 11 recoveries when changing only the recovery cover.

## Reproduction and audit

Run the drivers from the repository root in the licensed environment.
Use a fresh sibling directory containing the Python and shell drivers
with equal_02 available alongside. For each task index i, use
`bash "$d/launch.sh" high$i "$d/high.py" "$i"` first. Use the same launcher
for score.py, grow.py and replan.py in that order, giving each a distinct
log name. Preserve the rejected raw attempts. For task 1 rerun grow.py
with the extra argument goal. For task 2 repeat with goal, then with
verify_bridge to check the saved bridge after insetting. Then run expanded_high.py and expanded_score.py per task. Run summary.py and alternatives.py
once the four tasks are complete. Assertions must be enabled.
The source hashes, exact failure configurations and nominal paths are
checked for fixed replays. The final tables are [offline.csv](offline.csv)
and [comparisons.csv](comparisons.csv). In comparisons.csv, gain and
lost refer to fixed replays only. The replanned rows use zero placeholders.
The files scores0.csv through scores3.csv hold the cross-scores.

## Augmented graph with fresh 100/150 planning

M1–M4 recovered 64, 89, 104 and 107 of 160. Mean lengths were 1.099,
1.329, 1.845 and 1.674 rad. Mean M4 query time was 13.35 s plus 5.25 s
setup. M4 minus M3 per task was -1, -1, -9, +14. A single task accounts
for the aggregate lead. M4 averaged 52.4% longer than M1. There is no
evidence here of consistent wins. The paired higher-budget run is below.
All 64 nominal entries and 3,840 lock records across six conditions
passed summary checks, including reused controls. Minimum sampled system
memory available was 42.45 GiB.

## Augmented graph with fresh 1000/1500 planning

Expanded high-budget planning completed on all four tasks. M1–M4
recovered 56, 89, 94 and 106 of 160. M4 versus M3 had 2 wins, 1 tie
and 1 loss (25/27/29/25 vs 26/27/24/17). M4 averaged 1.231 rad vs
0.825 for M1 (+49.3%), 32.82 s per prepared query plus 5.31 s setup.
Across the two graphs, two budgets and four tasks, 6 of 16 M4 outputs
had a lower-cost feasible peer route under M4 by more than 1e-6.
Two of those six also had higher sampled recovery. This locates a
pipeline selection issue without isolating its stage. The other four
show why reducing objective cost cannot guarantee higher recovery.
These are repeated conditions on four tasks. Keep the main method
unchanged and report both solver sensitivity and length overhead.

[Feasible alternatives](alternatives.csv)
