"""Pack only new outputs. Original maps are restored from formal_d12_30."""
import csv,hashlib,json,sys,zipfile
from pathlib import Path
root=Path(__file__).resolve().parent
archive=root/'records.zip'
def sha():
    return hashlib.sha256(archive.read_bytes()).hexdigest()+'  records.zip\n'
tasks=json.loads((root/'protocol.json').read_text())['scenes']
results=[root/s['scene']/'result.json' for s in tasks]
files=results+[root/f'solve_{i}.log' for i in range(30)]+[root/name for name in ('solve_memory.csv','solve.exit_code.txt','batch.log')]
if sys.argv[1:]==['pack']:
    assert (root/'solve.exit_code.txt').read_text().strip()=='0'
    assert all(json.loads(f.read_text())['complete'] for f in results)
    temp=archive.with_suffix('.tmp')
    with zipfile.ZipFile(temp,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=9) as z:
        for f in files:z.write(f,f.relative_to(root).as_posix())
    with zipfile.ZipFile(temp) as z:
        assert all(z.read(f.relative_to(root).as_posix())==f.read_bytes() for f in files)
    temp.replace(archive)
    (root/'records.sha256').write_text(sha())
elif sys.argv[1:]==['restore']:
    assert (root/'records.sha256').read_text()==sha()
    with zipfile.ZipFile(archive) as z:
        for f in files:
            data=z.read(f.relative_to(root).as_posix())
            if f.exists() and data!=f.read_bytes():raise FileExistsError(f)
        for f in files:
            if not f.exists():
                f.parent.mkdir(exist_ok=True)
                f.write_bytes(z.read(f.relative_to(root).as_posix()))
else:raise SystemExit('Choose pack or restore')
print(len(files),'files checked')
