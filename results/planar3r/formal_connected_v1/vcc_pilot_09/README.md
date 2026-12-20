# Locked-goal and slice selection pilots (08 and 09)

These two-scene exploratory runs reuse the same candidate pool as pilot 07. No historical failure state, planner result or audit witness was used to choose the regions. No new IRIS inflation was run. In the new NPZ metadata, generation_seconds refers to the earlier raw and seed inflations. selection_seconds records the new selection. The same number of regions, margin and graph limits were applied to both backends.

## Selection and verification

Pilot 08 adds --lock-aware. For each scene, PRNG seed 721034 yields 64 uniform and 64 interpolated eligible configurations per joint (384 total). Interpolated points lie on lines from the start to sampled safe SSM goals. Only the sampled configuration is collision checked. No feasibility of the whole line is assumed. Keep states with at least one safe analytic locked IK goal and omit continuous degenerate cases. Both backends and both pilots share the same set, saved in the scene design files.

Each four-region subset must cover the nominal start and a reachable goal and include at least one guided candidate. The exploratory objective adds free volume fraction, fraction of safe SSM samples reachable from the start, fraction of locks with a covered safe IK goal, and twice the fraction with a connected start and goal in the locked slice. The extra weight favors connectivity. The cutoffs remain 135 cells, 2000 directed edges before start-component filtering and 80 ranked attempts. A projection LP for each overlapping pair yields an interval per joint. Each lock propagates reachability only across intervals containing its angle and only within the proposed subset. The independent check_design.py procedure reproduced both target coverage and connectivity using explicit 2D slices for all 1536 selected-cover cases per pilot. Boundary-only intersections can behave differently.

Pilot 09 adds --require-connected to require every selected parent to belong to the nominal start component. This addresses a blind spot in counting safe goals that lie in unreachable components. Uniform sampling of other disconnected components can still reward coverage of states never visited along nominal trajectories in pilot 08. Pilot 09 trades away free volume, so compare both protocols separately.

## Frozen-lock diagnostic

The previously saved NP trajectories provide a separate fixed sample with safe IK goals. They are specific to the original NP paths. This diagnostic measures graph connectivity before optimization and fallback. See [breakdown](bottlenecks.csv) for endpoint and component failures and the per-scene audit JSON for individual lock records.

| Scene / backend | Pilot 07 | Pilot 08 | Pilot 09 |
|---|---:|---:|---:|
| Circle NP2 | 12/42 | 12/42 | 12/42 |
| Circle ZO | 13/42 | 13/42 | 13/42 |
| Passage NP2 | 8/43 | 8/43 | 12/43 |
| Passage ZO | 3/43 | 3/43 | 3/43 |

For the ZO passage, 4/43, 31/43 and 3/43 respectively had both endpoints covered. In pilot 08, 28 of the 31 fell in distinct 3D components before slicing. In pilot 09 the other 40 lacked covered safe targets. The full 12-parent ZO candidate pool after the inset was already disconnected in this scene. A future candidate generation experiment should target bridges derived from scene geometry, keeping planner outcomes out of construction. Both audits returned 1 because the original reference passage cover admitted three collision samples. Every newly selected cover passed 500000 shared global draws per scene, 1000 local draws per region and vertex checks. These screens cannot certify a whole polytope.

## Reproduction

From the repository root, choose new directories. The original run used the native 9950X3D environment. Selection and online runs were isolated with systemd user services, MemoryHigh=20G, MemoryMax=24G, MemorySwapMax=0 and Nice=5. The online launchers also stopped their own benchmark below 12 GiB host available memory. Keep the original pilot directories for provenance.

```bash
source ~/.venvs/planar3r-drake/activate-planar3r.sh
base=results/planar3r/formal_connected_v1
python -B -m scripts.planar3R_vcc_guided "$base/vcc_pilot_02" "$base/repro08" --reuse "$base/vcc_pilot_06" --budget 4 --edge-limit 2000 --lock-aware --scenes rectangle_passage_01 circle_direct_01
python -B -m scripts.planar3R_vcc_guided "$base/vcc_pilot_02" "$base/repro09" --reuse "$base/vcc_pilot_06" --budget 4 --edge-limit 2000 --lock-aware --require-connected --scenes rectangle_passage_01 circle_direct_01
python -B -m scripts.planar3R_vcc_audit "$base/repro09" --samples 500000 --seed 406123 --scenes rectangle_passage_01 circle_direct_01
```

Repeat the audit for repro08. Inspect all rows including the baseline. See online_np2/run.sh and online_zo/run.sh inside each pilot for exact commands. Use new output paths for new runs. Checkpoints must match their individual passing audit records. The scripts in the saved result directories are verification utilities for these particular pilots. Run check_design and diagnose with python -m from the repository root. Run verify_pilot.py after both online jobs complete.

## Online comparison

[All seven rows including the prior pilot and NP reference](pilot_summary.csv). Each method has 60 locks per row. Time is the arithmetic mean of stage 1 plus stage 2 across four nominal solves and excludes shared geometry. Run times are single measurements on a shared workstation.

| Setting | Reliability slice / total | Length slice / total | Mean solve time (s) |
|---|---:|---:|---:|
| Original NP | 40 / 42 | 12 / 23 | 20.97 |
| 07 NP2 | 32 / 38 | 12 / 25 | 4.78 |
| 07 ZO | 29 / 35 | 14 / 29 | 11.74 |
| 08 NP2 | 32 / 38 | 12 / 25 | 5.24 |
| 08 ZO | 33 / 37 | 14 / 29 | 9.60 |
| 09 NP2 | 33 / 36 | 11 / 25 | 11.64 |
| 09 ZO | 28 / 34 | 14 / 29 | 80.43 |

Pilots 08 and 09 completed 16 nominal solves and 480 locks. All 269 saved nominal and successful recovery paths passed recursive checks. Maximum sampled online service usage was 5.637 GiB and minimum host availability was 39.984 GiB. No formal 30-scene VCC run was started. Pilot 08 improved ZO by two recoveries versus 07, while NP2 was unchanged. Requiring all parents in one component lost free volume and increased solve costs. Neither pilot surpassed the NP reference for the reliability objective. Two scenes do not justify freezing the policy.
