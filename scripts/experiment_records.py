"""Verify compact experiment records or restore missing working files."""
import argparse
import hashlib
import json
from pathlib import Path, PurePosixPath
import zipfile

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / 'results'


def sha(data):
    return hashlib.sha256(data).hexdigest()


def records():
    """Yield destination and content, including aliases with no separate ZIP payload."""
    for family in ('planar3r', 'spatial4r'):
        folder = RESULTS / family / 'archives'
        index = json.loads((folder / 'index.json').read_text())
        for batch, meta in index.items():
            if not batch.isidentifier():
                raise ValueError(batch)
            path = folder / (batch + '.zip')
            if sha(path.read_bytes()) != meta['sha256']:
                raise ValueError(f'Archive checksum mismatch {path}')
            with zipfile.ZipFile(path) as z:
                if len(z.infolist()) != meta['files']:
                    raise ValueError(f'Archive count mismatch {path}')
                for name in z.namelist():
                    if not name.startswith(batch + '/'):
                        raise ValueError(name)
                    yield folder.parent, name, z.read(name)

    for path in [RESULTS / 'planar3r/epsilon_small/records.zip',
                 RESULTS / 'spatial7r/equal_formal20/records.zip',
                 RESULTS / 'spatial7r/pilot_records.zip']:
        if sha(path.read_bytes()) != path.with_suffix('.sha256').read_text().split()[0]:
            raise ValueError(f'Archive checksum mismatch {path}')
        with zipfile.ZipFile(path) as z:
            if path.name == 'pilot_records.zip':
                index = json.loads(z.read('manifest.json'))
                if set(z.namelist()) != {'manifest.json'} | {v[0] for v in index.values()}:
                    raise ValueError('Pilot member list changed')
                for name, (member, digest) in index.items():
                    data = z.read(member)
                    if sha(data) != digest:
                        raise ValueError(name)
                    yield path.parent, name, data
            else:
                for name in z.namelist():
                    yield path.parent, name, z.read(name)

    # The small-offset study reused the original D12 checkpoints byte for byte.
    planar = RESULTS / 'planar3r'
    protocol = json.loads((planar / 'epsilon_small/protocol.json').read_text())
    with zipfile.ZipFile(planar / 'archives/formal_d12_30.zip') as z:
        for task in protocol['scenes']:
            for leaf in ('base.npz', 'audit.json'):
                name = task['scene'] + '/' + leaf
                yield planar / 'epsilon_small', name, z.read('formal_d12_30/' + name)


def checked_records():
    seen = set()
    for base, name, data in records():
        rel = PurePosixPath(name)
        target = base / rel
        if (rel.is_absolute() or '..' in rel.parts or '\\' in name or not rel.parts
                or target.resolve() != target or target in seen or target.is_symlink()):
            raise ValueError(f'Unsafe or duplicate path {target}')
        seen.add(target)
        if target.exists() and target.read_bytes() != data:
            raise ValueError(f'Local file differs from archive, preserved {target}')
        yield target, data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--restore', action='store_true', help='Create missing records only')
    args = parser.parse_args()
    # Check all archives and local conflicts before writing anything.
    count = present = total = restored = 0
    for path, data in checked_records():
        count += 1
        present += int(path.exists())
        total += len(data)
    if args.restore and present < count:
        for path, data in checked_records():
            if not path.exists():
                path.parent.mkdir(parents=True, exist_ok=True)
                with path.open('xb') as stream:
                    stream.write(data)
                if path.read_bytes() != data:
                    raise IOError(path)
                restored += 1
    print(f'Checked {count} records ({total / 2**20:.2f} MiB), '
          f'{present} already present, {restored} restored.')


if __name__ == '__main__':
    main()
