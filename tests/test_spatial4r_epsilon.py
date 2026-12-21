"""Check that the pilot records the weight used to solve each query."""
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from scripts import spatial4R_pilot as pilot


class EpsilonTests(unittest.TestCase):
    def test_reject_invalid_weight_before_loading_map(self):
        for value in (0, -0.1, np.nan, np.inf):
            with self.subTest(value=value), self.assertRaises(ValueError):
                pilot.solve(Path("."), epsilon=value)

    def test_weights_and_metadata(self):
        inputs = ({"sha256": "cover"}, None, [], [], np.zeros(4), np.zeros(3))
        regions = [SimpleNamespace(scores={"connected": 0.75})]
        geometry = ({"target_sha256": "target"}, regions, [], [], [], None)
        result = {"union_hull_baseline": dict(success=False, status="stub",
                                               hull_targets_sha256="target")}
        for options, expected in (({}, 0.01), ({"epsilon": 0.2}, 0.2)):
            with patch.object(pilot, "inputs", return_value=inputs), \
                    patch.object(pilot, "geometry", return_value=geometry), \
                    patch.object(pilot, "compare_goal_sets", return_value=result) as compare, \
                    patch.object(pilot, "write_json") as save:
                pilot.solve(Path("."), methods=("length", "connected"), **options)
                self.assertEqual(compare.call_args_list[0].args[5], [1.0])
                self.assertAlmostEqual(compare.call_args_list[1].args[5][0], expected + 0.25)
                self.assertEqual(save.call_args.args[1]["epsilon"], expected)
