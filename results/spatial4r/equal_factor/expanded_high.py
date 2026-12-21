"""Use the higher budget on the screened augmented graph."""
import sys,shutil
from pathlib import Path
from scripts.spatial4R_equal import arm,solve,replay,read
arm.select_robot("equal")
root=Path(__file__).parent
src=root/"expanded"/sys.argv[1]
dst=root/"expanded_high"/sys.argv[1]
dst.mkdir(exist_ok=True,parents=True)
assert not any(v["bad"] for v in read(src/"coverage.json").values())
for f in ("expanded.npz","cover.json","coverage.json"):
    shutil.copyfile(src/f,dst/f)
solve(dst,budget=(1000,1500))
replay(dst,"online")
