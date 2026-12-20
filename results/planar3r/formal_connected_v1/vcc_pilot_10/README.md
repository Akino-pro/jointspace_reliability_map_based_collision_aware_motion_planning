# Geometric bridge pilot 10, 2026-12-20

This exploratory comparison reuses the four pilot 08 parents without editing their halfspaces. No frozen failure positions or solver outcomes went into bridge generation. Compare [the per-method records](bridge_comparison.csv), [fixed lock diagnostics](bottlenecks.csv), [independent scoring checks](design.csv) and [audit metrics](audit/metrics.csv).

## Construction

1. Build the nonperiodic parent graph. For each component pair use LP bounds on the first joint. If a first-link collision plane lies strictly between the component ranges, the intermediate value theorem excludes a continuous crossing on this chart. This test is sufficient only. Failing to find a barrier does not prove reachability.
2. For each joint sample 4096 lines parallel to that axis (seed 812071). Clip each line against the parent halfspaces. Extend across the gap by 0.025 rad into each parent, then use 65 points and extra clearance as a preliminary filter. Shuffle deterministically and diversify by midpoint bins. For up to 100 attempts try progressively smaller transverse widths until 20 boxes qualify or the search ends.
3. For each box, bound all link displacements by the dot product of the remaining-chain lengths with the half-widths. Test the box center against obstacles inflated by that bound plus the link radius. Bisect uncertain cells along the greatest contribution. Reject actual collisions, exhausted limits and unresolved cells. Require a positive-interior overlap with each end parent. This conservative test concerns the new box under the analytic link model. The inherited parents have only sampled collision checks.
4. Select one box maximizing connected fraction on the 384 pilot 08 design locks, breaking ties by volume. The same design was used to select the original parents. These are design scores, not independent evaluation outcomes. Each selected cover was cross-checked using explicit slices. The frozen NP lock states are separate, and the online results use new paths. Region counts differ by one in the passage. This pilot isolates the effect of adding the selected box, without an equal-budget random placement control.

## Geometry

In circle_direct_01, the first link collides at an angle strictly between the two components in both covers. No bridge was added. The circle control retains every original halfspace. This observation applies to the chart without periodic edges.

In rectangle_passage_01, NP2 generated 439 candidate lines and ZO 1039. Both retained 20 certified candidates. The selected NP2 bridge runs along joint 1 and the ZO bridge along joint 2. Their exact bounds and input hashes are in the backend JSON records. Both covers now have five parents in the start component. NP2 reachable goal samples increased from 236 to 487 of 804 and ZO from 118 to 370. Graph edges increased from 818 to 1182 and from 340 to 1090, respectively. Lock-state coverage and connectivity remain distinct. A valid 3D connection can lie outside a fixed-angle slice.

The offline audit used seed 550193 for 500000 uniform draws per scene, 1000 hit-and-run samples per parent, vertex checks and 500 cross-checks against the Drake collision checker. All four candidate covers passed. The overall audit exit was 1 because the unchanged reference NP passage cover admitted one colliding sample. The online launchers checked individual VCC screen results, input hashes and a 2000-edge limit. The original NP reference was not rerun.

## Reproduction

Use fresh directories and source the workstation environment from the repository root. The selected online runs used MemoryHigh=20G, MemoryMax=24G, MemorySwapMax=0, Nice=5, MOSEK 2 threads, one benchmark at a time and a 12 GiB host reserve watchdog. The command lines below do not configure the outer systemd service.

```bash
source ~/.venvs/planar3r-drake/activate-planar3r.sh
base=results/planar3r/formal_connected_v1
python -B -m scripts.planar3R_vcc_bridge "$base/vcc_pilot_08" "$base/repro10"
python -B -m scripts.planar3R_vcc_audit "$base/repro10" --samples 500000 --seed 550193 --scenes rectangle_passage_01 circle_direct_01
```

For online commands see online_np2/run.sh and online_zo/run.sh. Change paths before launching a new batch. The stored generation times refer to the inherited source. New bridge computation times are in each backend's JSON file. Results from the two scenes do not establish a general ranking.

## Online and frozen results

The circle control reproduced the same success counts. In the passage, among 43 eligible original NP locks, all five new ZO connections were joint 3 locks. In each bridged cover 12 cases still lacked a covered goal, 23 had a path in the 3D graph but disconnected slices, and 8 were connected after the lock. No previously connected frozen case was lost.

| Passage method | Slice before / after | With fallback before / after | Stage 1 + 2 seconds before / after |
|---|---:|---:|---:|
| NP2 reliability | 14 / 14 | 20 / 20 | 7.01 / 12.99 |
| NP2 length | 6 / 8 | 16 / 15 | 6.79 / 12.55 |
| ZO reliability | 14 / 16 | 18 / 21 | 1.50 / 10.18 |
| ZO length | 2 / 2 | 16 / 16 | 1.67 / 10.38 |

Each entry uses 30 locks along that run's own nominal path. The ZO reliability path increased from 6.77 to 7.46 rad. The original reference NP reliability result was 23/30 on this scene. All 8 nominal solves succeeded. All 139 saved nominal and successful recovery paths passed recursive segment checks. Peak sampled online service memory was 3.336 GiB and minimum host availability was 42.188 GiB. The graph and path changes make this an exploratory result. Next evaluate a bridge only during post-failure slicing to hold the nominal paths fixed, preserving fallback outcomes separately.
