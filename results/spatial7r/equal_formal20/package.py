"""Pack raw run outputs for sync. Restore without overwriting changed files."""
import hashlib
from pathlib import Path
import subprocess
import sys
import zipfile
import json

root=Path(__file__).resolve().parent
archive=root/'records.zip'
def sha(data):
    return hashlib.sha256(data).hexdigest()
def local(key):
    path=(root/key).resolve()
    if not path.is_relative_to(root):raise ValueError(key)
    return path
if sys.argv[1:]==['restore']:
    with zipfile.ZipFile(archive) as z:
        assert sha(archive.read_bytes())==(root/'records.sha256').read_text().split()[0]
        for key in z.namelist():
            file=local(key)
            if file.exists() and file.read_bytes()!=z.read(key):
                raise FileExistsError(file)
        for key in z.namelist():
            file=local(key)
            if not file.exists():
                file.parent.mkdir(exist_ok=True,parents=True)
                file.write_bytes(z.read(key))
elif sys.argv[1:]==['pack']:
    subprocess.run([sys.executable,str(root/'report.py')],check=True)
    assert json.loads((root/'aggregate.json').read_text())['completed']==20
    files=[p for p in root.rglob('*') if p.is_file() and
           (p.relative_to(root).parts[0].isdigit() or p.relative_to(root).parts[0] in ['base','diagnostic','batch.log','memory.csv'])]
    temp=archive.with_suffix('.tmp')
    with zipfile.ZipFile(temp,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=9) as z:
        for p in sorted(files):z.write(p,p.relative_to(root).as_posix())
    with zipfile.ZipFile(temp) as z:
        assert len(z.namelist())==len(files)
        for key in z.namelist():assert z.read(key)==local(key).read_bytes()
    temp.replace(archive)
    (root/'records.sha256').write_text(sha(archive.read_bytes())+'  records.zip\n')
    print(len(files),'verified files',archive.stat().st_size,'bytes')
else:
    raise SystemExit('Choose pack or restore')
