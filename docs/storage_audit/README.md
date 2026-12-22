# Experiment storage audit

## Compact checkout on 22 December 2026

From the repository root use `python3 scripts/experiment_records.py` to
check all 30 archives and any local copies. Add `--restore` to recreate
missing records only. The checker compares existing files before writing
and rejects conflicts. A full restore creates about 402 MiB of files
before filesystem overhead. The paper comparison reads the archives
directly with `python3 results/comparison/summarize.py`.

| Dataset | Restored paths | Archive layout |
|---|---:|---|
| 3R | 1,595 | 13 indexed archives plus epsilon_small/records.zip and 60 shared D12 inputs |
| 4R | 5,384 | 14 indexed archives |
| 7R | 1,174 | equal_formal20/records.zip plus pilot_records.zip |
| Total | 8,153 | 30 ZIP files, 33.49 MiB |

The five 7R development studies share one ZIP containing 370 unique payloads
for 474 records. Its internal manifest.json maps each relative path to
the stored member and SHA-256. Restore with the script to recreate aliases
as independent files. The new 3R sensitivity run reuses D12 checkpoints
and audits, so its archive stores no extra copies of those 60 inputs.
Keep the existing 3R/4R indices, ZIP checksums, protocol files and scripts
with the archives. Exact restored paths are Git-ignored. The visible tables,
figures and scripts stay in their original folders.

Before cleanup, a separate compact checkout restored all 8,153 records.
Every original was compared byte for byte. Only verified, Git-ignored
copies and an idle empty lock were removed. No tracked file was deleted.
The comparison, 7R pilot and formal reports and the 3R sensitivity tables
were rebuilt. Local results/ allocation fell from about 468 to 47 MiB.
The compact results tree has 1,037 files including indices and ignore
rules. Git history, unrelated papers, legacy visualizations and local
licensing files are outside this cleanup. No remote changes were made.

## Earlier audit on 21 December 2026

The following inventory and cleanup files refer to the earlier expanded
working tree. Restore the data before attempting to repeat that audit.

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
