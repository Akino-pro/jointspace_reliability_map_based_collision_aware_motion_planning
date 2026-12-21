import unittest
import numpy as np
from scripts.spatial4R_arc import interpolate, predict, choose, GRIDS
from scripts.planar3R_iris_regions import ReliablePolytope


class ArcTests(unittest.TestCase):
    def test_duplicate_and_uneven_segments(self):
        path = np.array([[0.,0],[0.,0],[1.,0],[1.,3]])
        np.testing.assert_allclose(interpolate(path,[.25,.5,.75]),[[1,0],[1,1],[1,2]])
        with self.assertRaises(ValueError):
            interpolate(path[:2],[.5])

    def test_separate_scoring_and_validation(self):
        score = (np.arange(100)+.5)/100
        for grid in GRIDS.values():
            self.assertFalse(np.any(np.isclose(score[:,None],grid)))

    def test_union_across_parent_overlap(self):
        p = ReliablePolytope(np.vstack([np.eye(4),-np.eye(4)]),np.ones(8))
        valid = [(-.5,.5)]
        reach = [[valid,[]],[[],valid],[[],[]],[valid,valid]]
        c,s = predict(np.zeros((1,4)),[p,p],(None,[valid]*4,reach))
        np.testing.assert_array_equal(c,[[1,1,0,1]])
        self.assertEqual(s.sum(),4)
        with self.assertRaises(ValueError):
            predict(np.ones((1,4))*2,[p,p],(None,[valid]*4,reach))

    def test_tie_break_and_cost(self):
        base = dict(length=1.,weighted_cost=.3,normalized_cost=.3,arc_connected=50,arc_safe=75)
        rows = dict(length=base,connected=dict(base,length=2.,weighted_cost=.4,normalized_cost=.2,arc_safe=76))
        self.assertEqual(choose(rows),dict(weighted_cost="length",normalized_cost="connected",
                                          arc_connected="length",arc_safe="connected"))
