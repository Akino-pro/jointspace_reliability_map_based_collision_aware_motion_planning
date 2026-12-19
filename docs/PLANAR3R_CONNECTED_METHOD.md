# Planar 3R planning under single joint locks

Method snapshot, 2026-12-19. Use this note for the Methods and Limitations sections of [the paper](../overleaf%20paper/main.tex). The [experiment handoff](PLANAR3R_EQUAL_FAILURE_HANDOFF.md) contains the commands, execution history, data paths and outstanding work. All script names below are relative to `scripts/`.

## 1. Task and assumptions

The planar arm has three revolute joints with unit link lengths. The task constrains the Cartesian position only. In a fixed chart $Q=[-\pi,\pi]^3$, write the endpoint as

$$
x(q)=\sum_{k=1}^3 l_k (\cos \phi_k,\sin \phi_k)^T,
\quad \phi_k=\sum_{j=1}^k q_j,
\qquad S_g=\{q\in Q:x(q)=x_g\}.
$$

The experiments use $x_g=(1.5,1.5)$ and read the actual joint start from each frozen scene JSON. The workspace start is approximately $(0.5,0.5)$. Never reselect an IK solution for one planner. The 30 scenes combine circles or oriented rectangles with direct, offset and passage layouts, five scenes per combination. Read the exact obstacle list, dimensions, positions and orientations from each JSON. The arm model excludes self-collision. The analytical checker tests segments against obstacles enlarged by the 0.02 link radius. Drake uses thin full-length boxes of width and height 0.002 and enlarged obstacles. Record any discrepancy between these checks.

A single joint $j$ locks at its actual angle $c=q_j$ and stays fixed. The other joints remain actuated. The terminal task is unchanged, so any safe inverse image on $S_g$ is acceptable. There is no specified final orientation, dynamic feasibility model, simultaneous second lock or stochastic failure-time model. All lengths refer to Euclidean joint angles in radians.

## 2. Goal tracing and the kinematic map

`planar3R_two_point_ssm_views.py` samples a feasible wrist geometry and solves triangles for initial IK, then traces ordered branches by null-space prediction and pseudoinverse correction. The position Jacobian is $2\times3$. At regular points choose the unit right singular vector spanning its null space, oriented to agree with the preceding tangent. The step is $\min(0.01,0.3\sigma_{\min}/\max l_i)$. Correct to task residual at most $10^{-10}$, reject a failed correction or motion above 1.5 steps, and reject a regular trace if the smallest singular value falls below $10^{-8}$. Close after more than five samples when the periodic return distance is below 0.8 steps and tangent agreement exceeds 0.5. Limits are 20,000 trace steps, 80 attempts and two regular branches. Special cases handle full extension and the three cancellation families at unit target radius for equal links. For the benchmark planning seed 0, the goal map uses seed 1.

`ssm_geometry.py` unwraps each ordered branch before projection. This assumes intersample angular changes below $\pi$. Encode a seam crossing by lower > upper, split it into two chart intervals, and use $[-\pi,\pi]$ for a full revolution. The nonperiodic GCS chart has no implicit edges between opposite faces. See [SSM_FIX_LOG.md](../SSM_FIX_LOG.md).

For each joint, test membership of its angle in the union of projected branch ranges. This gives $F_{kin}(q)$, the kinematic candidate set. The original bounding-box construction cuts the chart along those endpoints, unions recoverable joint IDs across branches, then looks up the score. Do not sum branch scores. The scalar kinematic map is retained for reporting. With the connectivity option enabled, the graph is built directly from the intervals in Section 4. Testing kinematic membership alone does not establish a safe goal or a path.

## 3. Reliability convention

Let $p_j$ be independent lock probabilities in the reliability model, $r_j=1-p_j$, $a_0=\prod_k r_k$, $a_j=p_j\prod_{k\ne j}r_k$, and $Z=a_0+\sum_j a_j$. The denominator conditions on zero or one fault. In this repository the lookup uses

$$
R(F)=\begin{cases}
0 & F=\varnothing,\\
(a_0+\sum_{j\in F}a_j)/Z & F\ne\varnothing.
\end{cases}
$$

The empty-set value is an explicit scoring convention. A literal conditional probability including no fault would give $a_0/Z$ even there. For $p_j=1/3$ the inputs to the reliability functions are $r_j=2/3$, giving $a_0/Z=0.4$, $a_j/Z=0.2$ and scores 0, 0.6, 0.8, 1 for 0, 1, 2, 3 recoverable joints. Preserve the joint IDs even when two scores agree. The score differs from the empirical fraction of forced single locks that succeed. In particular, equal weighting of three forced locks gives $|F|/3$ for an ideal classifier at one state. See `planar3R_bbox_reliability_partition.py` and `helper_functions.py`.

## 4. From IRIS coverage to recovery intervals

For an environment, load the collision-free cover approximation $U=\bigcup_i P_i$, $P_i=\{q:A_i q\le b_i\}$. The planning sets are convex polytopes. The inflation ellipsoids are internal to IRIS. An unchanged collision model permits reuse of a geometric cover. Seed choice may still bias coverage. A changed goal requires new goal samples, reachable intervals, scores and target sets. Changed obstacles, geometry, margins, limits or collision policy require a matching cover.

### 4.1 Edge intervals

For each nonempty pairwise overlap and lock axis, compute

$$
E_{ik}^j=\left[\min_{q\in P_i\cap P_k} q_j,\max_{q\in P_i\cap P_k} q_j\right].
$$

`planar3R_merge_audit.overlaps` uses six coordinate LPs per overlapping pair, with early rejection for infeasible pairs. Convexity makes this interval exact for the supplied polytopes up to LP tolerance. The edge survives a lock at $c$ precisely when $c\in E_{ik}^j$ in the closed-set model. This calculation precedes reliability subdivision. The old 0.25-degree sweep in the audit module is not called in the connected planner.

### 4.2 Goal intervals from the same ordered SSM

The ideal seed $G_i^j$ is the axis projection of $S_g\cap P_i$ restricted to collision-free goals. `planar3R_ssm_interval_audit.recovery_intervals(..., clip=True)` constructs an estimate. Within each branch, mark analytically safe samples inside each parent with tolerance $10^{-9}$. Split at index gaps or chart jumps over 0.02 rad in Euclidean norm. Project each consecutive run by its coordinate extrema. For neighboring safe samples with a short step, also clip their chord $q(t)=a+t(b-a)$ against $A_iq(t)\le b_i$, $0\le t\le1$. Project the retained part, including chords whose endpoints are both outside. Keep disjoint intervals separate. Do not interpolate across branches, unsafe endpoints or chart seams.

Clipping estimates the location of a crossing. Interior chord points can violate the FK equality. Very narrow features, missed branches, near-singular traces and seam gaps can change the estimated intervals. In the corrected benchmark map one ordered branch contained 1,320 points and the maximum sampled position residual was about $10^{-10}$. Over the historical 1,800 lock records, sample runs alone missed one recorded recovery. Clipping matched all recorded slice outcomes. These checks reuse old trajectories and provide empirical validation only. The audit CSV columns raw, corrected and predicted mean current samples, a second correction, and correction plus clipping, respectively. The raw column after rerunning the audit already uses the repaired tracer.

### 4.3 Propagation and its geometric interpretation

Initialize $I_i^{j,0}=G_i^j$ and repeat synchronously in both directions.

$$
I_i^{j,t+1}=I_i^{j,t}\cup\bigcup_{k\in N(i)}(I_k^{j,t}\cap E_{ik}^j).
$$

Merge only overlapping or touching intervals. Stop at equality or after $N-1$ passes for $N$ parents. At a fixed angle, the recurrence reaches exactly the nodes at most $t$ edges from a seeded node. Any reachable node has a simple path with at most $N-1$ edges. A slice $P_i\cap\{q_j=c\}$ is convex. Thus a point in that slice can be joined by straight segments to successive overlap witnesses and finally to the goal. This argument uses one and the same angle along the entire path. Conversely, disconnected components of a finite union of closed bounded slices cannot be joined within that union. This is a cover-level result conditional on correct seeds, exact arithmetic and consistent slice handling. It does not guarantee physical recovery, optimizer success or completeness outside $U$.

### 4.4 Scored convex cells

For $q\in P_i$ set $F_i(q)=\{j:q_j\in I_i^j\}$. `connected_regions` partitions each chart axis at the surviving interval endpoints and classifies each open interval by its midpoint. Cartesian products give boxes, which are clipped by the parent halfspaces. Ignore intervals of width at most $10^{-10}$ and use the existing Chebyshev-center test with radius above $10^{-8}$ for full-dimensional cells. Retain parent identity. Closed cell boundaries may share labels from different sides. Isolated recoverable angles are not represented as full-dimensional cells.

This direct partition skips redundant kinematic cuts. Earlier experiments explicitly subdivided and merged full-face neighboring boxes with matching $F$ inside a parent. The current planner does not run that separate merge sweep. There are at most eight masks in 3R, but an arbitrary number of disconnected pieces per mask. Arbitrary convex hulls across cells can fill collision gaps. Preserve the exact union when considering additional merges.

## 5. Paired two-stage motion planning

`planar3R_two_stage_gcs_planner.plan_two_stage` builds bidirectional edges for intersecting cells, then retains components meeting the fixed start. Bounding boxes screen pairs before LP feasibility testing. If HiGHS returns Unknown, the adjacency code minimizes a common nonnegative slack and checks its witness at tolerance $10^{-8}$. For weights $w_i$, the piecewise-linear path objective is

$$
J=\sum_{s}w_{i(s)}\|q_{s+1}-q_s\|_2,
\qquad
w_i=0.01+1-R(F_i) \quad\text{or}\quad w_i=1.
$$

The second choice is the length-only control. Each pair shares a cover, full partition, start, hull targets, solver, tolerances and budgets. The baseline still uses the subdivided graph. A separate kinematic-only ablation would change the graph unless explicitly controlled.

1. `planar3R_ssm_envelopes.py` builds local convex hulls from corrected, chart-separated SSM samples with nominal arc spacing 0.044 rad. Recursively divide using a bound of twice the maximum distance from samples to the endpoint chord, with geometric tolerance 0.025. The bound concerns the sampled polyline. The local hull can include off-manifold points. The planning envelopes use a coarser representation than the interval seeds.
2. Intersect each hull with reachable cells. Under `--require-goal-sample`, retain a hull/cell pair only when at least one of that envelope's samples is contained in the cell, collision-free and within $10^{-7}$ of the task. This reduces spurious intersections but can discard a valid narrow intersection between samples.
3. Stage 1 solves one GCS problem over all retained hull targets with the chosen weights. Project the selected endpoint onto the local SSM by minimizing squared joint distance subject to FK equality, cell halfspaces and local coordinate bounds. Test exact sample candidates and up to eight nearby SLSQP starts. Check residual, region membership and collision. See `goal_set_baselines.py`.
4. Stage 2 solves a fresh GCS problem from the original start to the fixed projected goal using the same objective. The projected connector alone is insufficient. Validate returned geometry, costs, FK and sampled collisions. The algorithm uses relaxation and rounding with finite budgets. Global optimality of the endpoint or trajectory is not established.

The paired benchmark sets 100 rounded candidates and 150 rounding trials per nominal stage, MOSEK relative conic gap $10^{-4}$, default rounding seed 0, and disables periodic edges. The solver gap, the weight offset 0.01 and the hull tolerance 0.025 have different meanings. The geometric setup is cached within a scene. The current worker computes interval propagation and graph construction during setup, even though they can be precomputed. It does not persist a ready-to-query interval graph across runs.

## 6. Fault injection and replanning

`planar3R_equal_failure_benchmark.py` interpolates each final path by cumulative Euclidean arc length after removing repeated arc coordinates. For each $j=1,2,3$ inject one lock at each fraction $k/11$, $k=1,\ldots,10$. Paired observations share scene, joint ID and normalized progress. Their physical failure states and lock angles may differ.

`planar3R_post_failure_planner.py` checks the fault state and immediate task completion, solves locked IK analytically, then discards colliding targets. Locking J1 transforms the target into the first-link frame. Locking J2 or J3 combines adjacent links into an effective vector with an angular offset. Generic cases have at most two physical IK solutions. Degenerate continuous goal sets are separately reported. Substitute $q_j=c$ into each original parent to obtain $A_{i,-j}u\le b_i-A_{i,j}c$. Retain positive-interior slices, rebuild 2D adjacency and restrict to components containing the failed state. Pass all connected safe targets to one unit-weight GCS solve with a common sink, 200 rounded paths and 300 trials. Restore the locked coordinate, check endpoints within $10^{-6}$ and sample collisions at joint-space step 0.01. Thin or boundary-only contacts may be treated differently by propagation and this online solver.

Only `no_path_in_iris_coverage` triggers the optional grid fallback. It tries 121 and 301 cells per active dimension with a shared Linux timer budget of 0.5 s per fault. The obstacle padding adds half a grid step times the sum of remaining-chain lever lengths for the active joints. Attach endpoints to nearby cells using checked segments and search a four-neighbor graph. Keep the actual lock, check FK and collision, and reject late results. The returned polyline is feasible under these tests without additional length optimization. Native computation may delay timer delivery. A timeout or a coverage miss does not establish physical infeasibility. Always retain the original slice status, the fallback outcome and the elapsed times.

## 7. Reporting and limits

For a successful nominal path calculate $L=\sum_s\|q_{s+1}-q_s\|_2$ and $\bar R=L^{-1}\int_\gamma R(q)\,ds$. The original JSON field mean_path_reliability uses the kinematic map. `summarize_planar3R_connected.py` recomputes the connected score by splitting each segment at parent faces and interval endpoints, combining recoverable IDs from incident parents at subsegment midpoints. Numerical tolerances, boundaries and overlapping parents can produce small differences from inferring the score from solver cost. Report both scores. Neither is the forced-lock success fraction.

Report paired recovery fractions with common denominator $30n$ per method for $n$ jointly successful scenes. Keep nominal failures and scheduled end-to-end counts visible. Report slice outcomes separately from the bounded fallback. For uncertainty estimates resample paired scenes together, preserving all joint and progress trials within each scene. The 30 lock observations along one trajectory are correlated. Separate shared geometry time, nominal solves, post-lock search, fallback and peak memory. Per-process RSS depends on the run history. The original exploratory mixture of first-pass and replay results is documented in the [run record](../results/planar3r/ssm_fixed_connected_30/README.md).

Future comparisons must separate improvements in cover quality from changes in goal selection and scoring. Evaluate each cover on identical frozen lock states for a geometric diagnostic, then on paths produced by each planner for the end-to-end experiment. For 4R and 7R revisit goal-set representation, locked IK dimensionality, collision geometry, branch completeness and graph growth before extending any claim. The periodic projection fix exists in these models, while this connected-map implementation and its current evidence are specific to 3R.
