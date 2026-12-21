# Spatial 4R, IRIS-only recovery and candidate optimality

This is the current evaluation criterion. It supersedes fallback-inclusive
comparisons for the research question. The eight previously selected tasks
and all 32 nominal paths were held fixed. All 2,560 locks were solved again
with direct fallback disabled. No external grid, bridge, expansion or
off-cover segment is allowed after failure. Count every scheduled lock,
including missing IK, missing coverage and failed searches.

## Offline representation

The covers and maps are those of [pilot 03](../arc_pilot_03/README.md).
The four newer tasks covered 863/1,047 safe goal samples. This is a
design-curve statistic. Global free volume, covered goals and reachable
locked slices are distinct quantities. No maximum-coverage claim is made.

For a path q(s) parameterized by normalized joint-space arc length s, let
C_j(q; U) indicate that the current state connects to a safe goal IK
inside the slice of the fixed IRIS union U at the locked joint angle.
For equal single-joint failures and uniform progress, the desired score is

    P_U(q) = integral from 0 to 1 of sum_j C_j(q(s); U) / 4 ds.

Under exact geometry, nested safe expansion U ⊆ V preserves every existing
slice path. Therefore P_V(q) ≥ P_U(q) for any fixed q in U. The best
attainable score over all admissible paths cannot decrease either if
the search space retains every prior path. Larger sampled volume alone
does not imply nesting. Neither statement guarantees that an approximate
planner returns a maximizing path.

The current M4 cost integrates 0.01 + 1 − R over unnormalized path length.
For 0 through 4 recoverable joints, the implementation gives R values
0, 4/7, 5/7, 6/7 and 1. The equal single-lock success fractions are
0, 1/4, 1/2, 3/4 and 1. The cost and probability need not induce the
same ranking, even with exact coverage. For example, a hypothetical unit
path with two recoverable joints throughout costs 0.296, while a path
of length 2.2 with three throughout costs 0.336. Minimizing cost prefers
the lower success fraction. This illustrates the objective mismatch,
not a measured robot example.

## Online replay

The selector uses 100 arc midpoints and the union of predicted joint
masks over containing parents. The four candidates come from M1–M4.
Validation A uses 1/11 through 10/11 and B uses 0.05 through 0.95 by
0.10. For each task and grid the reference is the largest measured
slice success count among its four paths, with ties allowed. Selection
does not see the validation labels. These are repeated measurements on
existing tasks. They do not provide a global optimum or a new holdout.

| Strategy | Earlier A /160 | Earlier B /160 | Newer A /160 | Newer B /160 |
|---|---:|---:|---:|---:|
| M1 length | 73 | 77 | 56 | 58 |
| M2 kinematic | 90 | 89 | 70 | 71 |
| M3 safe IK | 87 | 86 | 84 | 85 |
| M4 original weighted planner | 83 | 83 | 87 | 89 |
| Minimize M4 cost among four | 86 | 87 | 89 | 91 |
| Minimize length-normalized cost | 86 | 87 | 91 | 94 |
| Maximize predicted connected joint fraction | 91 | 90 | 91 | 94 |
| Best measured candidate per task | 91 | 90 | 91 | 94 |

The arc selector tied or achieved the best observed candidate on every
task on both grids. It requires four candidate solves (about 26.42 s
prepared on the newer tasks vs 6.52 s for M4 alone). The archived
nominal times were reused. A larger or different candidate set can
produce a higher score. Numerical IK and GCS can miss feasible solutions.

[Earlier choices](previous_choices.csv) · [Newer choices](new_choices.csv)
· [Earlier summary](previous_summary.json) · [Newer summary](new_summary.json)

For a formal study, compare nested covers on fixed states first, then
replan at each budget. Record per-task shortfall from the best available
candidate, solve time, nominal length and recovery results separately.
Fix the failure distribution and path-length constraints before comparing
methods. Check whether the selected path retains its advantage on new
tasks and at denser independent validation positions.

## Reproduction

Use the project environment from the repository root. Copy protocol.json,
run.sh, score.sh and the four folders 4–7 (cover.json, coverage.json,
expanded.npz and nominal.json only) to a fresh output directory. Tasks
0–3 read the frozen np_pilot_02 covers and nominal plans. For each index
0–7 run score.sh INDEX inside a systemd service with the limits documented
in pilot 03. No legacy flag is needed. Summarize with
`python -B -m scripts.summarize_spatial4R_arc OUTPUT`. The validator
checks the source hashes, lock, endpoint, segment safety and that no
fallback was attempted. All monitored runs had at least 44 GiB available.
