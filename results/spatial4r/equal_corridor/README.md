# Geometry-only screening for equal-link spatial 4R

## Offline protocol

[Criteria](criteria.json) were recorded before running the screen.
The constants and complexity caps are exploratory choices. The five
previously unused goal-obstruction tasks 5–9 come from equal_distinct.
The first qualifying index is the primary pilot. The remaining qualifying
task is reported separately as an additional check. No earlier cohort
has been changed. Only the immutable maps, geometry and scores are used
during screening. The previous outcomes were already known when designing
the rule, so historical agreement is descriptive.

For each task, trace safe goal samples reachable from the start in the
IRIS parent overlap graph. Draw a goal uniformly from the reachable
discrete samples, choose among minimum-hop parent chains, and draw a
point in each consecutive overlap using hit-and-run. Join those points
inside convex parents. These paths are geometry probes, with no
reliability-based optimization. Draw two independent batches of 64.
Sample 40 arc-length midpoints per route. Compare counts of joints with
safe goals and with connected safe goals. Under the equal model these
counts determine M3 and M4 weights. As in the existing predictor, membership
in overlapping parents uses the union of reachable intervals.

Each batch needs 10% mean sampled length with different scores. At least
25% of its routes must have differences at 5% or more of their samples.
Also require pairwise distinct M2–M4 vectors, at most 300 nodes and
1,800 edges. These are sample estimates for the specified route family.
They do not predict a recovery gain or prove exact path exposure.

[All probes](probes.csv) · [Decision](decision.json) · [Historical comparison](historical_check.csv)

In 10 previous weight-distinct cases, local screening flagged 4 of 5
where at least one selected M3/M4 path traversed differing weights and
none of the other 5. The missed scene was dev 3. In the five unused
scenes, 6 and 7 passed. The sampled means were 21.2% and 22.3% for 6,
16.2% and 16.1% for 7. Scene 9 also exceeded the graph size cap.

## Online protocol

All methods use the same frozen cover in a given scene, epsilon 0.01
for M2–M4, 100/150 per stage, four seed pairs and minimum native cost.
Candidate validation is enabled in both stages for all methods. Identical
first-stage calls within each method are reused. Forty IRIS-only locks
per selected method cover ten arc fractions and all four joints. The
actual exposure fractions use the assigned region of every selected
segment, unlike the geometric probe's union test. Query time sums the
four solves per method and excludes graph preparation. Parallel load
affects timing.

## Reproduction

Copy the drivers, protocol.json and criteria.json to a fresh sibling
folder. Use the licensed environment and PYTHONPATH set to the repository
root. Run base.py then grow.py for 5–9 via launch.sh, with a log label,
driver path and index. Run probes.sh and run probe.py on the historical
dev 2–3, old 3–5 and new 0–4 groups. Run online.sh, then secondary.sh
for the separately reported index 7, and compare.py. No trial labels are
used in probe.py or decide.py. The archive and size audit lives under
docs/storage_audit and is unrelated to scene selection.

## Results

See results/spatial4r/equal_corridor/README.md. Offline screening
uses two independent batches of 64 geometric paths per task. The
historical local rule flagged 4 of 5 exposed cases and none of the
other 5. This historical comparison is descriptive. Of unused
indices 5–9, only 6 and 7 passed the local and graph-size screens.
The earlier ten-task cohort remains unchanged. Offline builds of 6
and 7 took 179.3 and 107.1 s, with 133/160 and 171/279 safe design
samples covered.

Online. Primary pilot 6 recovered 14/12/24/24 for M1–M4 out of 40
each. M3/M4 lengths were 1.981/1.654 rad. Differently weighted
segments covered 44.2%/30.6% of those paths. Secondary case 7 recovered
10/20/11/18, M3/M4 lengths 0.911/0.868 rad and differing segments
76.4%/13.4%. M4 query sums were 40.95 and 31.06 s excluding setup.
Both cases had actual path exposure. M4 tied M3 once and won once,
but lost to M2 on 7. No general superiority claim. Minimum sampled
available memory was 40.66 GiB.

Storage. See docs/storage_audit/README.md. No original result was
deleted or changed. A verified temporary archive reduced the 902
3R JSON files from 235.86 to 15.90 MiB. Raw paths remain required
by current tools. The design-only alternative overlaps this estimate.

[Primary](pilot.csv) · [Secondary](secondary.csv) · [Primary exposure](route_reserve6.csv) · [Secondary exposure](route_reserve7.csv)
