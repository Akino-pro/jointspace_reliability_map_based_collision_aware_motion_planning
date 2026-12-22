# Paired equal-link 7R coverage and search checks

On a compact checkout, first run `python3 scripts/experiment_records.py --restore`
from the project root before using individual run or replay scripts.

The five scene IDs refer to the original equal_independent cohort. The
copied design.json identifies that original selection, including the digest
in each protocol. Follow-up settings are described below. No scene is
reselected on the new weights. Stage logs record parallel execution, so
wall times are descriptive and depend on concurrent load.

1. Retain the two original IRIS-NP parents in order. Grow overlapping
   regions until at least 30% of the same safe trace samples are covered.
   Follow the previous geometric intake rule in grow.py. Try radius 0.90
   initially and shrink the region by a 0.04 inset when accepted. Each
   intake.json stores proposals, settings and checks. Validate the complete
   cover with 5,000 samples per region. Expansion timing includes candidate
   selection and intake checks. It omits initial trace preparation and the
   final independent validation.
2. Replay the original configurations and joint locks against the new cover
   (fixed.json). Confirm exact equality of the stored failure states. The
   only changes here are the new parents and their effect on the map and
   solver. Rebuild the map and plan on the original nominal domain using
   the first two parents and full recovery cover. The partition, pruning
   and weights can change. Use the original 100/150, 0/0 and conditional
   retry rule. Replay all new trajectories (recovery.json).
3. Separately use the original scene 1 graph and parents with M4 and change
   both nominal stages to 400 paths and 600 attempts. Keep the 24 IK starts
   and 100/150 recovery settings throughout. Budget results are diagnostic
   and never substituted for the original scores.
4. Run report.py to verify source hashes, event identities and graph inputs.
   The first five scenes share a design family. Common recovery lengths
   use only successes shared by all methods in that variant, matched by
   scene, arc fraction and joint. The common subset can change by variant.
   Gained and lost compare to the original at the same index. Only the
   fixed comparison holds configurations constant.

From the repository root, on the configured host, a clean sibling directory
with these scripts and design.json can reproduce the stages using the
following commands. Each invocation below uses one guarded service.
Existing completed stages are skipped. Do not edit checkpoints in place.

```bash
z=results/spatial7r/equal_followup
EQUAL7R_OUTPUT="$z" bash "$z/run.sh" "$z/workers.py" grow 0 1 2 3 4
EQUAL7R_OUTPUT="$z" bash "$z/run.sh" "$z/workers.py" follow budget 0 1 2 3 4
python3 "$z/report.py"
```

The original run overlapped different scenes in separate guarded services
with up to five workers per service. Each service used MemoryHigh 6 GiB,
MemoryMax 8 GiB, zero swap, one BLAS and solver thread per worker, and
a 16 GiB system available memory stop threshold. resources.json aggregates
one-second samples by timestamp. Short peaks between samples may be missed.
