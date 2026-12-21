# Frozen planar 3R experiments

Thirteen ZIP archives hold 1,472 original files from completed batches.
The [index](index.json) records SHA-256 hashes, sizes and file counts.
Reports, protocols, CSV tables, plots, code, and small standalone results
remain directly available. Git tracks the archives in place of raw trials,
IRIS checkpoints, intermediate data and supporting logs for these batches.

## Restore on another computer

Before replaying a run or regenerating summaries, run this from the
repository root with Python 3. The standard library is sufficient.

```sh
python3 scripts/planar3r_archives.py --restore
```

The command verifies the archive hashes and creates missing files at
their original paths. It stops on any existing file with different bytes.
Preserve local changes before resolving a mismatch. Running the command
again is safe. Omit --restore to verify an already populated checkout.

The exact archived paths are ignored by Git. Edits there will be invisible
to Git status and will not change the ZIP files. Use a fresh output
directory for new runs. The CSV attributes preserve original working-tree
line endings. Earlier commits still contain the uncompressed artifacts.
Replacing the current tree does not shrink the existing Git history.

## Validation

A clean checkout restored all 1,843 original files byte for byte. The
formal_d12_30 offline, online and sweep summary commands reproduced
the original summaries and tables. The restore was also tested with a
missing file, an existing edited file and an already complete checkout.
