"""Read-only results inventory. Count hardlinks once and measure per-file gzip sizes."""
from pathlib import Path
import subprocess,hashlib,zlib,csv,collections,json
out=Path(__file__).parent
tracked=set(subprocess.check_output(["git","ls-files","-z","results"]).decode().split("\0"))
rows=[]
seen={}
dup={}
groups=collections.defaultdict(lambda:[0]*6)
for p in sorted(Path("results").rglob("*")):
    if p.is_symlink() or not p.is_file(): continue
    st=p.stat()
    ident=(st.st_dev,st.st_ino)
    if ident in seen:
        continue
    seen[ident]=str(p)
    if p.name.endswith(".memory.csv"): kind="memory"
    elif p.suffix==".log":kind="log"
    elif p.name=="design.json":kind="design"
    elif p.suffix==".json":kind="other_json"
    else:kind="other"
    h=hashlib.sha256()
    compressor=zlib.compressobj(6,zlib.DEFLATED,31)
    n=0
    with p.open("rb") as f:
        while block:=f.read(131072):
            h.update(block)
            n+=len(compressor.compress(block))
    n+=len(compressor.flush())
    duplicate=dup.setdefault(h.hexdigest(),str(p))!=str(p)
    for key in ("total",kind,p.parts[1]+"/"+kind):
        a=groups[key]
        for j,b in enumerate((1,st.st_size,st.st_blocks*512,n,st.st_size*duplicate,st.st_size*(str(p) in tracked))):
            a[j]+=b
    if duplicate and st.st_size>=65536:
        rows.append((str(p),dup[h.hexdigest()],st.st_size))
with (out/"sizes.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(("category","files","bytes","allocated","gzip_bytes","identical_extra_bytes","git_tracked_bytes"))
    for k,v in sorted(groups.items()):
        w.writerow((k,*v))
        if "/" not in k: print(k,v[0],*[round(q/2**20,3) for q in v[1:]])
with (out/"duplicates.csv").open("w") as f:
    w=csv.writer(f,lineterminator="\n")
    w.writerow(("file","identical_to","bytes"))
    w.writerows(sorted(rows,key=lambda r:-r[-1]))
