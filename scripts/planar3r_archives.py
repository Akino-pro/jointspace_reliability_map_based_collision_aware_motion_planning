"""Verify archived 3R experiments or restore missing files without overwriting."""
import argparse
from pathlib import Path

if __package__:
    from .spatial4r_archives import verify
else:
    from spatial4r_archives import verify


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--restore", action="store_true", help="Restore missing files only")
    args = parser.parse_args()
    verify(Path(__file__).resolve().parents[1], args.restore, dataset="planar3r")
