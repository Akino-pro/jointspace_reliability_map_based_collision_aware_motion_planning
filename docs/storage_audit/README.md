# Experiment storage audit

On 2026-12-21, cleanup removed 43 duplicate nonempty logs and
replaced 280 identical JSON, NPZ and CSV copies with hard links.
All unique contents and data paths were verified. Local allocation
fell by 2,744,320 bytes (2.62 MiB). Git and cloud tools may store
linked paths separately. See docs/storage_audit/cleanup.csv for the
retained file and SHA-256 of each entry. In-place writes to a linked
file change every alias. Use a fresh output directory, or replace
the path atomically before editing it independently. Scripts, locks,
empty files and run-status records remain independent.

[Cleanup manifest](cleanup.csv)

Scope is results/ in this working tree. The inventory counts each inode once, skips symlinks, and
hashes each file with SHA-256. [Sizes](sizes.csv) includes both logical
bytes and filesystem blocks. Duplicate sizes are an upper bound because
readers may need distinct paths. [Examples](duplicates.csv) list identical
files at least 64 KiB. These are observations, not a deletion manifest.

The clearest opportunity is cold storage of the 3R JSON results. A test
archive of 902 files reduced 235.86 MiB to 15.90 MiB. The overlapping set
of 52 design.json files alone reduced 96.24 MiB to 5.22 MiB. Savings
cannot be added. [Verification](verified.json) was performed by streaming
every member through SHA-256 and comparing with the original. Temporary
archives were discarded. The JSON inputs remain active dependencies,
including scripts/summarize_planar3R_formal.py and scripts/planar3R_np_seeding.py.
Keep original paths and exact bytes for replay and digest checks.

If space is tight, exclude routine progress logs and per-second memory
traces from cloud sync after preserving error logs, resource summaries,
and logs linked by reports. Keep protocols, raw trials, IRIS checkpoints,
selection manifests, drivers and summaries accessible. Do not strip
fields or reformat JSON in place. Most 3R files are tracked by Git.
A working-tree size reduction does not remove repository history or
establish a corresponding cloud saving. No remote usage was measured.

From the project root, run python docs/storage_audit/inventory.py and
python docs/storage_audit/verify.py to refresh the reports. The audit
scripts write only their reports and temporary verification archives.
