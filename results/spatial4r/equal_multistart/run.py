"""Two-by-two stage seed diagnostics on the frozen expanded graphs."""
import sys, shutil
from pathlib import Path
from scripts.spatial4R_equal import arm,read,solve,METHODS
arm.select_robot("equal")
root=Path(__file__).parent
i,pair=sys.argv[1:]
assert pair in ("01","10","11")
src=root.parent/"equal_factor"/"replanned"/i
folder=root/pair/i
folder.mkdir(exist_ok=True,parents=True)
for f in ("cover.json","coverage.json","expanded.npz"):
    shutil.copyfile(src/f,folder/f)
base=read(src/"nominal.json")
solve(folder,rounding_seeds=tuple(map(int,pair)),methods=tuple(reversed(METHODS)))
data=read(folder/"nominal.json")
for k in ("geometry_sha256","target_sha256"):
    assert base["stats"][k]==data["stats"][k]
for name,m in data["methods"].items():
    assert m["graph_task_sha256"]==base["methods"][name]["graph_task_sha256"]
    assert m["solver_settings"]["rounding_seed"]==int(pair[0])
    assert m["stage2_solver_settings"]["rounding_seed"]==int(pair[1])
