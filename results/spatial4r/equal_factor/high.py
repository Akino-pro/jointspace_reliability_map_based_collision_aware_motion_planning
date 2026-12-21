import sys, shutil
from pathlib import Path
from scripts.spatial4R_equal import arm,read,solve,write_json,METHODS
from scripts.spatial4R_pilot_replay import replay
arm.select_robot("equal")
root=Path(__file__).parent
i=sys.argv[1]
src=root.parent/"equal_02"/i
dst=root/"original_high"/i
dst.mkdir(exist_ok=True,parents=True)
for name in ["cover.json","expanded.npz","coverage.json"]:
    shutil.copyfile(src/name,dst/name)
old=read(src/"nominal.json")
missing=[m for m in reversed(METHODS) if not (src/f"{m}_check.json").exists()]
solve(dst,methods=missing,budget=(1000,1500),filename="fresh.json")
data=read(dst/"fresh.json")
for m in METHODS:
    if m not in missing:
        other=read(src/f"{m}_check.json")
        assert other["cover_sha256"]==data["cover_sha256"]
        for k in ("geometry_sha256","target_sha256"):
            assert other["stats"][k]==data["stats"][k]
        data["methods"][m]=other["methods"][m]
    assert data["methods"][m]["success"]
for k in ("geometry_sha256","target_sha256"):
    assert old["stats"][k]==data["stats"][k]
write_json(dst/"nominal.json",data)
replay(dst,"online")
