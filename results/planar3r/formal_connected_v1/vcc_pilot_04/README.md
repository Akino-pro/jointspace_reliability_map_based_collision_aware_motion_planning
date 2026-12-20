# Two-scene offline VCC pilot, 2026-12-20

These are diagnostic checkpoints only. No VCC online solves were launched. All directories below are relative to results/planar3r/formal_connected_v1. The exact settings, stopping round, output count, warnings and generation time are in each raw run's sidecars and logs. The worker used Drake 1.60.0 with one thread, seed 31000, edge checks at 0.02 rad, 70 visibility points per round, at most 8 rounds, 3 inflation iterations and up to 8 retained regions. The outer loop uses successive one-round calls with prior sets and a persistent random generator. It stops on the region cap, 90% estimated coverage of free configurations in a fixed 4096-point draw, or the round limit. If a round overshoots, the first eight regions are kept. This is a retained-region budget. It does not equalize generation time.

## Pilot sequence

1. vcc_pilot_01 used epsilon 0.01 and margin 0.02. Of 50,000 common configurations per scene, NP2 / ZO admitted 37 / 51 collisions on the circle and 7 / 30 in the passage. This first audit predates the vertex check.
2. vcc_pilot_02 used epsilon 0.0005 and margin 0.06. On 250,000 new draws per scene and vertex tests, each new cover had at least one collision witness. The original NP rectangle cover also admitted two collisions, independently confirmed with the scalar geometry routine and Drake. The new NP2 logs contain closest-collision solver warnings. Do not infer region safety from solver completion.
3. vcc_pilot_03 used the second pilot's regions with a 0.08 rad inward offset of non-chart faces. The ZO passage lost access to every goal from the start component. The original NP run's 59 nominal and 1059 successful recovery paths passed recursive midpoint checks with conservative link displacement bounds (depth 18). See [per-path checks](../vcc_pilot_03/original_np_paths.csv).
4. vcc_pilot_04 applied a separate 0.04 rad inward offset to the same raw regions. The four adjusted VCC covers had zero observed collisions among 500,000 common independent configurations per scene, 1000 interior draws per region and all vertices. Sampling cannot certify a full polytope. The audit returned 1 because the unmodified NP passage admitted two colliding configurations. Preserve the baseline and all failures.

## Fourth pilot results

| Scene | Cover | Estimated free coverage | Safe goals in start component | Both lock endpoints covered | Connected locks | Directed graph edges |
|---|---|---:|---:|---:|---:|---:|
| circle_direct_01 | NP | 87.21% | 400/828 | 42/42 | 25/42 | 1156 |
| circle_direct_01 | NP2 + inset | 87.00% | 356/828 | 41/42 | 12/42 | 1132 |
| circle_direct_01 | ZO + inset | 83.16% | 365/828 | 41/42 | 12/42 | 3424 |
| rectangle_passage_01 | NP | 89.15% | 683/804 | 43/43 | 27/43 | 1728 |
| rectangle_passage_01 | NP2 + inset | 88.37% | 251/804 | 28/43 | 0/43 | 904 |
| rectangle_passage_01 | ZO + inset | 88.83% | 96/804 | 30/43 | 2/43 | 10834 |

The lock set pools the two original NP methods' saved failure configurations with at least one safe IK goal. All covers see the same locks. The set is conditioned on NP paths. Connectivity here counts graph reachability without optimization or fallback. This is not a new recovery success rate. Graph sizes use the planner's geometry-only mode. The selected source of each adjusted cover is hashed in the NPZ. Generation times in the adjusted rows refer to the raw second pilot. Original NP generation times came from older checkpoints on a different machine. Do not compare those times. Independent systemd jobs had 20 GiB MemoryHigh, 24 GiB MemoryMax, no swap and a 12 GiB host reserve check for generation and audit workers. The peak recorded per worker was below 0.5 GiB. Some offline diagnostics overlapped generation, so times are preliminary.

Keep the raw files separate. Before freezing a setting, examine safe-goal component coverage and disconnected slices in the passage. Test a shared goal-aware seed policy or a common extra region budget in a separate pilot without using method-specific failures as seeds. Recheck graph size before running GCS.

## Reproduction from the repository root

Use new output paths. Generation and audit commands default to the two pilot scenes. Supply --scenes all to the generator for a separate full comparison. For the audit pass explicit scene names. A nonzero audit status with a complete CSV and a failed screen records a rejected cover.

```bash
source ~/.venvs/planar3r-drake/activate-planar3r.sh
base=results/planar3r/formal_connected_v1
raw="$base/repro_raw"
adjusted="$base/repro_inset"
python -B -m scripts.planar3R_vcc_batch --output "$raw" --epsilon 0.0005 --margin 0.06
python -B -m scripts.planar3R_vcc_inset "$raw" "$adjusted" --margin 0.04
python -B -m scripts.planar3R_saved_path_audit "$base/np" "$adjusted/paths.csv"
python -B -m scripts.planar3R_vcc_audit "$adjusted" --samples 500000 --seed 101014
```

The shell commands above do not apply systemd limits. Use the workstation's systemd-run wrapper when sharing the host.
