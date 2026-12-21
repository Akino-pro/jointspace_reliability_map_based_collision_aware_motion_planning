from pathlib import Path
import sys
from scripts.spatial4R_equal import arm,run
arm.select_robot("equal")
root=Path(__file__).parent
for phase in ("base","grow"):
    run(root,phase,int(sys.argv[1]))
