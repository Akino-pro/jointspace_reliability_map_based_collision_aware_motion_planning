"""Diagnostic: tighten MOSEK restrictions only. Do not relax path checks."""
from pathlib import Path
from unittest.mock import patch
import runpy,os,json
from pydrake.solvers import MosekSolver,SolverOptions
from gcs.linear import LinearGCS
out=Path(os.environ['EQUAL7R_OUTPUT'])
original=LinearGCS.solveGCS
def solve(self,rounding,preprocessing,verbose):
    opts=SolverOptions()
    opts.SetOption(MosekSolver.id(),"MSK_IPAR_NUM_THREADS",1)
    for key in ("REL_GAP","PFEAS","DFEAS"):
        opts.SetOption(MosekSolver.id(),"MSK_DPAR_INTPNT_CO_TOL_"+key,1e-9)
    self.options.restriction_solver=MosekSolver()
    self.options.restriction_solver_options=opts
    return original(self,rounding,preprocessing,verbose)
(out/'restriction.json').write_text(json.dumps(dict(solver='mosek',threads=1,REL_GAP=1e-9,PFEAS=1e-9,DFEAS=1e-9)))
with patch.object(LinearGCS,'solveGCS',solve):
    runpy.run_path(str(Path(__file__).parent.parent/'equal_pilot/plan.py'),run_name='__main__')
