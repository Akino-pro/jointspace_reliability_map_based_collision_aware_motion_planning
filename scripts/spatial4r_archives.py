"""Verify frozen 4R archives and optionally restore missing files, never overwrite."""
import argparse
import hashlib
import json
from pathlib import Path, PurePosixPath
import zipfile


def verify(root, restore=False, *, dataset="spatial4r"):
    if dataset not in {"planar3r", "spatial4r"}:
        raise ValueError(dataset)
    base = root / "results" / dataset
    folder = base / "archives"
    index = json.loads((folder / "index.json").read_text())
    count = restored = 0
    seen = set()
    for batch, entry in index.items():
        if not batch.isidentifier():
            raise ValueError(batch)
        archive = folder / (batch + ".zip")
        if hashlib.sha256(archive.read_bytes()).hexdigest() != entry["sha256"]:
            raise ValueError(f"Archive checksum mismatch: {batch}")
        with zipfile.ZipFile(archive) as z:
            if len(z.infolist()) != entry["files"]:
                raise ValueError(f"Member count changed: {batch}")
            for name in z.namelist():
                path = PurePosixPath(name)
                if (path.is_absolute() or ".." in path.parts or "\\" in name
                        or path.parts[0] != batch or path in seen):
                    raise ValueError(f"Invalid member: {name}")
                seen.add(path)
                target = base / path
                if target.resolve() != target or target.is_symlink():
                    raise ValueError(f"Unexpected symlink: {target}")
                content = z.read(name)
                if restore and not target.exists():
                    target.parent.mkdir(parents=True, exist_ok=True)
                    with target.open("xb") as stream:
                        stream.write(content)
                    restored += 1
                if not target.exists() or target.read_bytes() != content:
                    raise ValueError(f"Missing or changed local data: {target}")
                count += 1
    print(f"Verified {count} files across {len(index)} batches, restored {restored}.")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--restore", action="store_true", help="Create missing files only")
    args = parser.parse_args()
    verify(Path(__file__).resolve().parents[1], args.restore)
