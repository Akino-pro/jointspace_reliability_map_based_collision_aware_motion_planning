import unittest
from collections import Counter
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock, patch

from scripts import planar3R_formal as formal
from scripts.summarize_planar3R_formal import dist, paired


class FormalTests(unittest.TestCase):
    def test_fixed_order_and_balance(self):
        with TemporaryDirectory() as d:
            out = Path(d)
            formal.intake(out)
            formal.intake(out)
            cfg = formal.read(out/"intake.json")
            self.assertEqual(Counter(formal.SLOTS), cfg["quotas"])
            rows = [x for slot in cfg["slots"] for x in slot]
            for key in ("seed", "scene", "start", "goal"):
                self.assertEqual(len({str(x[key]) for x in rows}), 30*32)
            for index,slot in enumerate(cfg["slots"]):
                self.assertTrue(all(x["scene"].startswith(formal.SLOTS[index]+"_") for x in slot))

    def test_solver_options_by_dimension(self):
        with patch.object(formal,"solve_with_shared_tolerance") as solve:
            for dim in (2,3):
                solver = Mock(retain_rounded_results=True)
                solver.regions = [Mock()]
                solver.regions[0].ambient_dimension.return_value = dim
                formal.fast_nominal(solver,True,True,False)
                solve.assert_called_with(solver,True,dim==2,False)
                self.assertEqual(solver.retain_rounded_results,dim==2)

    def test_paired_tasks_and_empty_timing(self):
        self.assertEqual(dist([]),dict(n=0))
        self.assertEqual(dist([1,2,3])["median"],2)
        p = paired([21,23,25],[18,20,22])
        self.assertEqual(p["bootstrap95_pp"],[10,10])
        self.assertEqual(p["wins"],3)
        self.assertEqual(paired([2],[2])["sign_test_p"],1)
