# Paired obstacle benchmark for planar 3R and spatial 4R / 7R

## Research question

Does reliability-aware GCS improve task completion after a single locked-joint failure, and what tradeoff does it make in joint-space path length?

## Scenario matrix

Run 30 paired scenes per robot: 2 obstacle shape families × 3 layouts × 5 seeded instances. The two planners run on every scene, giving 60 nominal planning records per robot and 180 across all three robots. Recovery trials are linked records and do not count toward the 180.

| Robot | Shape families | Layouts |
| --- | --- | --- |
| Planar 3R | Circle, rotated rectangle | Single offset obstacle, single obstacle across the direct route, two obstacles forming a narrow passage |
| Spatial 4R and 7R | Sphere, oriented cuboid | Same three layouts in 3D, accounting for link clearance |

Vary pose and size with recorded seeds. Match corridor clearance or obstruction severity across shape families where practical. Pre-screen endpoints for collision under the shared robot model before either planner runs. Keep all admitted scenes in the denominator, including scenes where both methods fail. Record rejected seeds and reasons. Pilot the narrow-passage cases, especially for 7R, before freezing geometry ranges and resource budgets.

## Paired methods

- Reliability-aware GCS uses the project's reliability-weighted objective.
- Length-only GCS minimizes joint-space path length on the same graph formed by intersecting IRIS regions with reliability cells. The map may be used afterward to score the baseline trajectory.
- Share the scene, starting configuration, admissible goals, graph, solver, candidate budgets, validation tolerances, and hardware and container limits within each pair. Log actual settings and graph size. A length-only baseline on an unsplit IRIS graph is a possible separate comparison.

## Failure protocol and metrics

1. Report nominal planning success over all 30 admitted scenes per robot and method. A success must pass endpoint and collision checks within budget.
2. For locked-joint recovery, use the same failure joint and normalized path-progress fraction for both methods. The locked angle comes from each trajectory at its own failure configuration. Use the same post-failure planner and validation rules. Freeze the progress definition, joint/progress schedule, and number of trials before formal runs. Report paired recovery success on scenes with two valid nominal paths, and separately report end-to-end completion over the scheduled scene-trials, counting nominal planning failures as non-completions.
3. Save unweighted joint-space path length and mean reliability on the nominal trajectory. Compute mean reliability as the integral of the project reliability map along the path divided by path length, splitting segments at map boundaries or using a shared numerical integration rule. State the zero-length convention before running. Compare length and reliability primarily on jointly successful scenes and report the paired sample count.
4. Report both-success, reliability-only success, length-only success, and both-failure counts for paired outcomes. If running multiple failure trials per scene, retain scene-level pairing in summaries and uncertainty estimates.

## Record schema

Nominal: robot, scene ID, seed, obstacle family/layout/geometry, start, goal, method, solver and budgets, graph size, nominal success, failure reason, path length, mean path reliability, runtime, validation status, and result path.

Recovery: robot, scene ID, method, trial ID, joint, progress fraction, failure configuration, locked angle, recovery success, failure reason, recovery path length if available, and endpoint/collision checks. Distinguish unreachable goal, disconnected region coverage, solver failure, timeout, memory/resource limit, and validation failure.

Before the formal runs, freeze obstacle ranges and clearance rules, scene and failure seeds, numerical tolerances, solver and memory budgets, and the output schema. Pilot runs inform those choices and are excluded from the formal counts.

