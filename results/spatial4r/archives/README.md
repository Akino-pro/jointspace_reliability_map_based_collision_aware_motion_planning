# Frozen spatial 4R data

The 14 ZIP files contain 5,384 raw files from the archived experiments.
Reports, summaries, ordinary CSV tables, protocols and source files are
directly available in the batch directories. The ZIP files contain
per-trial data, IRIS checkpoints, supporting JSON, logs and memory traces.
The index records archive SHA-256 hashes, file counts and sizes.

On another computer, run the following from the repository root before
replaying or regenerating any experiment summaries.

```sh
python3 scripts/spatial4r_archives.py --restore
```

This restores missing files, checks all archive hashes and compares every
payload byte. Existing files are never overwritten. Running the command
without --restore verifies an already populated checkout. A mismatch
stops the check. Preserve any local changes before resolving it.

The ignore list applies only to exact archived paths. New paths remain
visible in Git. Git will not report edits to archived payloads at those
same paths. Use a new batch directory for new runs. Editing a local copy
does not update its archived version. Avoid editing frozen data in place,
especially where local hard links share storage. Restore produces
independent regular files and does not require hard-link support.
