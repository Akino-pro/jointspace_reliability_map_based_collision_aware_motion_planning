# Pilot 11 — frozen-path recovery replay, 2026-12-20

**Across 360 paired conditions, swapping the recovery cover changed zero final outcomes.** On seven joint 3 locks, the extra bridge provided a successful slice route where the original cover needed grid fallback.

## Design

The primary experiment uses all 240 saved locks from pilot 08, including the unchanged circle control. The reverse comparison uses the 120 passage locks from pilot 10. The circle geometry was unchanged, so its nominal paths are included once. Each path has ten interior arc fractions for each of three joints. The two recovery covers were solved afresh at each exact state, with alternating order, 180 first calls each. The input hashes and software versions are in [protocol.json](replay/protocol.json).

The program checks archived states against the path interpolated by arc length, verifies checkpoint hashes and original halfspaces, and checks lock angle, configuration and safe IK targets across solves. Each pair shares a physical state. Comparisons across nominal paths match joint and normalized progress only. No nominal planning time is included. The solver used two MOSEK threads, a 1e-4 relative conic gap and a 0.5 s fallback budget. No fallback timed out. All 402 successful recovery paths passed segment, endpoint and fixed-joint checks. The same-cover replay reproduced every archived slice and total success flag.

## ZO reliability method, rectangle_passage_01

| Nominal path | Recovery cover | Slice / 30 | Grid rescues / attempts | Total / 30 | Median / P95 online (ms) |
|---|---|---:|---:|---:|---:|
| 08 | 08 | 14 | 4 / 6 | 18 | 12.0 / 162.1 |
| 08 | 10 | 14 | 4 / 6 | 18 | 13.7 / 162.9 |
| 10 | 08 | 9 | 12 / 14 | 21 | 12.7 / 192.0 |
| 10 | 10 | 16 | 5 / 7 | 21 | 13.7 / 143.3 |

The seven substitutions occur at J3 progress 1/11 through 7/11 on the pilot 10 path. On that path the bridge halves fallback attempts. These are 30 correlated trials per row and a single timed replay. The tail latency difference needs replication.

The net gain from 18 to 21 tracks the change in nominal path in this pilot. With either recovery cover, the counts for J1, J2 and J3 change from 5, 3, 10 to 3, 8, 10. The new path loses J1 fractions 6 and 7, gains J2 fractions 3 through 7, and keeps J3 unchanged. Use 11 as the denominator for these fractions. This scene does not justify a general claim for either cover. NP2, the length baseline and the circle control had identical paired slice and total outcomes across the two recovery covers.

## Files and replay

- [Summary](replay/summary.csv), [paired outcomes](replay/paired.csv), [verification](verification.txt) and 12 group JSONs in replay/.
- From the repository root activate the local Drake environment and run python -B -m scripts.planar3R_recovery_bridge_replay --output NEW_DIRECTORY. Use an unused directory. [run.sh](run.sh) records the exact guarded launch for this experiment. Use a new output root for subsequent launches. The monitored worker ran under a systemd user service with MemoryHigh=20G, MemoryMax=24G, MemorySwapMax=0 and Nice=5. The monitor reserved 12 GiB host memory. Peak worker RSS was 404216 KiB.
- Run verify.py from the repository root to check these specific outcomes. The data are exploratory and must remain separate from formal NP results.
