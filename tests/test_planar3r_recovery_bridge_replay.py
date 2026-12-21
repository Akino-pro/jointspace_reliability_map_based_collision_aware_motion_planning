import importlib.util
import unittest

import numpy as np


@unittest.skipUnless(importlib.util.find_spec("pydrake"), "Requires Drake")
class FrozenReplayTests(unittest.TestCase):
    def setUp(self):
        from scripts.planar3R_recovery_bridge_replay import FRACTIONS
        trials = []
        for joint in range(1,4):
            for f in FRACTIONS:
                q = [min(3*f,1),max(3*f-1,0),0.]
                trials.append(dict(failed_joint=joint,progress_fraction=f,
                                   failure_configuration=q,locked_angle=q[joint-1]))
        self.method = dict(success=True,waypoints=[[0,0,0],[1,0,0],[1,0,0],[1,2,0]],recovery=trials)

    def test_arc_length_and_order(self):
        from scripts.planar3R_recovery_bridge_replay import frozen_trials
        self.method["recovery"].reverse()
        result = list(frozen_trials(self.method))
        self.assertEqual(len(result),30)
        self.assertEqual(result[0]["failed_joint"],1)
        np.testing.assert_allclose(result[0]["failure_configuration"],[3/11,0,0])

    def test_duplicate(self):
        from scripts.planar3R_recovery_bridge_replay import frozen_trials
        self.method["recovery"][1] = self.method["recovery"][0]
        with self.assertRaises(ValueError):
            list(frozen_trials(self.method))

    def test_shifted_state(self):
        from scripts.planar3R_recovery_bridge_replay import frozen_trials
        self.method["recovery"][0]["failure_configuration"][2] = .01
        with self.assertRaises(ValueError):
            list(frozen_trials(self.method))

    def test_changed_lock(self):
        from scripts.planar3R_recovery_bridge_replay import frozen_trials
        self.method["recovery"][0]["locked_angle"] += .01
        with self.assertRaises(ValueError):
            list(frozen_trials(self.method))
