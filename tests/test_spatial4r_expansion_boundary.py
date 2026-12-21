import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
from scripts import spatial4R_expand as growth


class ExpansionBoundaryTests(unittest.TestCase):
    def test_no_initial_goal_coverage(self):
        ref = [0.1, 0.2, 0.3, 0.4]
        cfg = dict(reference=ref)
        with TemporaryDirectory() as root:
            folder = Path(root)
            base = folder / "base"
            base.write_bytes(b"test")
            inputs = cfg, base, [], [], np.zeros(4), np.zeros(3)
            with patch.object(growth, "inputs", return_value=inputs), \
                    patch.object(growth.arm, "compute_ssms", return_value=([np.array([ref, ref])], {})), \
                    patch.object(growth.arm, "collision_free", return_value=True), \
                    patch.object(growth, "covered", return_value=np.array([False])), \
                    patch.object(growth, "generate_regions") as generate, \
                    patch.object(growth, "scene_metadata", return_value={}), \
                    patch.object(growth, "save_iris_checkpoint", side_effect=lambda f,*args:f.touch()):
                generate.side_effect = RuntimeError("within options.configuration_space_margin")
                growth.expand(folder, 0)
                np.testing.assert_array_equal(generate.call_args.kwargs["seeds"][0], ref)
                self.assertFalse(cfg["growth"][0]["accepted"])
                self.assertEqual(cfg["final_hits"], 0)
                generate.side_effect = RuntimeError("unexpected error")
                with self.assertRaisesRegex(RuntimeError, "unexpected error"):
                    growth.expand(folder, 0)
