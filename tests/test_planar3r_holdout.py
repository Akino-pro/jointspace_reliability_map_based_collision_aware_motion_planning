import unittest

import numpy as np

from scripts.planar3R_holdout import shrink
from scripts.planar3R_iris_regions import ReliablePolytope
from scripts.summarize_planar3R_holdout import paired


class HoldoutTests(unittest.TestCase):
    def test_inset(self):
        p = ReliablePolytope(np.vstack((np.eye(3), -np.eye(3))), np.array([1.,1.,np.pi,1.,1.,1.]))
        start = [.99,0.,0.]
        original = shrink(p,.04,None)
        self.assertFalse(original.contains(start))
        preserved = shrink(p,.04,start)
        self.assertTrue(preserved.contains(start))
        np.testing.assert_allclose(preserved.b,[.995,.96,np.pi,.96,.96,.96])
        np.testing.assert_array_equal(shrink(p,.04,[1.1,0.,0.]).b,original.b)
        self.assertEqual(p.b[0],1.)

    def test_pairs(self):
        t = dict(failed_joint=2,progress_fraction=.5,locked_angle=.1,
                 slice_success=False,success=True,fallback_seconds=.1)
        r = dict(t,slice_success=True)
        del r["fallback_seconds"]
        row, = paired([t],[r])
        self.assertTrue(row["fallback_before"])
        self.assertFalse(row["fallback_after"])
        self.assertTrue(row["success_after"])
        with self.assertRaises(ValueError):
            paired([t],[dict(r,locked_angle=.11)])
        with self.assertRaises(ValueError):
            paired([t],[])
