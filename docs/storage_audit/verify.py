"""Measure lossless archives in temporary storage and verify every member."""
from pathlib import Path
import tempfile,hashlib,tarfile,json
def check(paths):
    manifest={p.as_posix():hashlib.sha256(p.read_bytes()).digest() for p in paths}
    with tempfile.TemporaryDirectory() as tmp:
        name=Path(tmp)/"results.tar.gz"
        with tarfile.open(name,"w:gz",compresslevel=6) as dest:
            for p in paths: dest.add(p,recursive=False)
        with tarfile.open(name,"r:gz") as src:
            for member in src:
                assert hashlib.sha256(src.extractfile(member).read()).digest()==manifest.pop(member.name)
        assert not manifest
        return dict(files=len(paths),original_bytes=sum(p.stat().st_size for p in paths),archive_bytes=name.stat().st_size,verified=True)
out=Path(__file__).parent
result={}
for label,files in [("design",Path("results").rglob("design.json")),("json_3r",Path("results/planar3r").rglob("*.json"))]:
    result[label]=check(sorted(files))
    print(label,result[label],flush=True)
(out/"verified.json").write_text(json.dumps(result,indent=2)+"\n")
