# Goal-guided offline and online pilots, 2026-12-20

Use the [paired online records](comparison.csv) and [offline diagnostics](audit/metrics.csv) separately. Each online planner generated its own nominal paths and locks. The offline diagnostic reused the original NP paths' locks with safe IK solutions. Those frozen states favor the original cover and were excluded from seed and subset selection.

## Design

- Pilot 05 stopped when the second passage seed lacked clearance for NP2. Pilot 06 filtered goal candidates using workspace padding and 128 deterministic directions at joint distance 0.13 rad. These tests are heuristic. Each backend received the same three separated goal configurations and one corridor point 55% along a sampled visible segment from the start. For these pilots the candidates used seed 31100 + index, a 0.005 rad starting ball and the raw pilot 02 inflation settings. Some inflation iterations reported solver or seed containment warnings. Keep the logs in seeds/. The retained guided regions of pilot 07 all contained their own seeds after the 0.04 rad inset.
- Pilot 06 kept six regions from the raw VCC and guided pool, maximizing the sum of estimated free-space coverage and the fraction of safe goal samples reachable from the start. The design draw used seed 192734. The passage connected 11/43 frozen locks for NP2 and 7/43 for ZO, up from 0 and 2 in pilot 04. The respective directed graphs had 3734 and 23358 edges. No online solve was run with these six-region covers.
- Pilot 07 reused the seed inflations and ranked four-region subsets using the same objective. Reject more than 135 cells or 2000 directed edges before start-component filtering. The first 20 candidates failed the passage ZO limits, so the search cap increased to 80 for both backends. Candidate 22 passed. These exploratory budgets have not been frozen. Some selections kept only the corridor seed alongside VCC regions. Pilot 06 and 07 changed the number of regions as well as the graph check.
- Each new cover passed 500000 common uniform samples per scene (seed 406123), 1000 interior draws per region and all vertices. The audit command returned 1 because three sample points in the original reference NP passage cover were in collision. Only the four screened VCC covers were run online. Their launchers verified the checkpoint hashes. No sampling test certifies continuous safety of entire regions.

| Scene | Compact cover | Frozen locks connected | Both endpoints covered | Directed edges after filtering |
|---|---|---:|---:|---:|
| Circle | NP2 | 12/42 | 41/42 | 528 |
| Circle | ZO | 13/42 | 41/42 | 1266 |
| Passage | NP2 | 8/43 | 31/43 | 818 |
| Passage | ZO | 3/43 | 4/43 | 696 |

## Online results

Each cell is pure slice / total recoveries out of 60 scheduled locks across two scenes. All nominal paths succeeded. Original NP rows come from the earlier formal run on this workstation.

| Cover | Reliability | Length only |
|---|---:|---:|
| Original NP | 40 / 42 | 12 / 23 |
| Guided NP2 | 32 / 38 | 12 / 25 |
| Guided ZO | 29 / 35 | 14 / 29 |

The two compact pilots used separate benchmark processes sequentially, with two MOSEK threads per solve. Worker logs and settings are in online_np2/ and online_zo/. Peak sampled service memory was 2.232 and 3.398 GiB respectively. All 8 nominal and 127 successful recovery paths passed recursive segment checks. The two-scene result does not establish a population ranking. The next design should measure locked goal coverage during subset selection with independent design configurations. In the ZO passage, the fixed start was covered for all 43 locks but only 4 had a covered goal. Preserve the present pilot as a speed and coverage comparison.

## Reproduction

Run from the repository root with fresh output directories. Use the workstation service limits (MemoryHigh=20G, MemoryMax=24G, MemorySwapMax=0) and the shared-host memory guard. Audit output includes the original reference failure described above. Inspect each cover before online use.

```bash
source ~/.venvs/planar3r-drake/activate-planar3r.sh
base=results/planar3r/formal_connected_v1
python -B -m scripts.planar3R_vcc_guided "$base/vcc_pilot_02" "$base/repro06" --budget 6 --scenes rectangle_passage_01 circle_direct_01
python -B -m scripts.planar3R_vcc_guided "$base/vcc_pilot_02" "$base/repro07" --reuse "$base/repro06" --budget 4 --edge-limit 2000 --scenes rectangle_passage_01 circle_direct_01
python -B -m scripts.planar3R_vcc_audit "$base/repro07" --seed 406123 --samples 500000 --scenes rectangle_passage_01 circle_direct_01
```

For the exact online commands see [NP2](online_np2/run.sh) and [ZO](online_zo/run.sh). Adapt the pilot root for a new run. The saved launchers use existing results on resume. Run verify_pilot.py in this directory to regenerate comparison.csv from the reference and both saved online outputs.
