# Six new 3R scenes, 20 December 2026

This is an exploratory IRIS-NP comparison on six new obstacle seeds in the same
layout families as the earlier benchmark. It does not extend the formal 30-scene
sample or establish a VCC result. The two protocols reuse the same raw parent
inequalities and the same scene list. Never pool them as nine independent scenes.

## Intake and protocol change

The [original intake](../heldout_3r_01/protocol.json) used a uniform 0.04 rad
inset outside chart faces. Both offsets and rectangle passage lost the fixed
start. Their raw start margins were 0.00982, 0.00813 and 0.00137 rad respectively.
Before any planning outcomes, we added a separate [protocol](protocol.json)
that caps each inset at half the face slack for raw parents containing the
start. This changed both offsets and both passages, including circle passage
which had already passed. Both direct covers were unchanged. No scene was replaced.

Both protocols checked 500,000 uniform configurations, 1,000 samples per
retained region and every vertex per distinct cover. No collision was detected
in covered configurations. These finite checks cannot establish continuous
safety of the entire cover. Successful saved paths passed an independent
segment check. Each scene uses a shared base cover for all three nominal
planners. Connected and length share cells and hull targets. Kinematic builds
its own cells and targets. Treat comparisons with kinematic as pipeline effects.
Both stages use 100 rounded paths and 150 trials, with MOSEK relative gap
1e-4 and two threads per solver. These are candidate limits, with no fixed
nominal time limit. Each eligible grid fallback has a 0.5 s budget.

## Start-preserving results

All 18 nominal plans succeeded. Each was evaluated at ten arc fractions per
joint, equally weighted. Trials within a scene are correlated. Across planners
the fractions correspond to different configurations.

| Planner | Slice /180 | Grid calls | Grid rescues | Total /180 | Mean length (rad) | Mean stages 1+2 (s) |
|---|---:|---:|---:|---:|---:|---:|
| Connected | 104 | 32 | 26 | 130 | 6.652 | 135.55 |
| Kinematic | 54 | 83 | 59 | 113 | 6.552 | 3.96 |
| Length | 42 | 77 | 57 | 99 | 5.032 | 122.15 |

Connected exceeded length in final recoveries in all six scenes. Against
kinematic it won both direct and both passage scenes but lost both offsets
(24 vs 26 and 23 vs 26). Most of its net gain came from the two direct scenes.
Despite fewer grid calls its online p95 was 240 ms versus 132 and 92 ms.
Concurrent jobs and graph sizes affect timings. Circle passage alone took
684 s with 5,032 connected edges versus 4.64 s with 658 kinematic edges.

The direct scenes had first-link barriers on the chart. The four other scenes
each received one extra recovery box. Frozen nominal states gave 360 exact
pairs. Grid calls fell from 138 to 113. All 25 replacements were J3 rescues
(3 connected, 16 kinematic, 6 length). No final outcome changed, with 253
successes on each side. Rectangle passage had no replacements.

See [scene rows](scenes.csv), [paired trials](paired.csv) and
[per-joint statistics](summary.json). The summary script checks hashes,
parent preservation, arc locations, pairing and successful trajectories.
To recheck both archives from the repository root on this workstation run

```bash
source ~/.venvs/planar3r-drake/activate-planar3r.sh
for o in results/planar3r/heldout_3r_01{,_start}; do
    python -B -m scripts.summarize_planar3R_holdout "$o"
done
```

For fresh runs copy each run.sh to a new directory and adjust its out variable.
Run the original prepare phase first, then copy each scene's raw.npz into the
corresponding start-preserving folder before its prepare phase. Use the
following for each phase with o set to the new directory and phase set to
prepare or run. Existing audited scenes and completed plans are skipped.
Prefer sequential runs on shared machines.

```bash
systemd-run --user --pipe --wait --collect --working-directory="$PWD" \
  -p MemoryHigh=20G -p MemoryMax=24G -p MemorySwapMax=0 -p Nice=5 \
  /bin/bash "$o/run.sh" "$phase"
```
