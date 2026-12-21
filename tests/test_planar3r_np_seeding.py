import unittest

import numpy as np

from scripts.planar3R_np_seeding import Pool, SEEDS, distance, path_pool
from scripts.planar3R_iris_regions import ReliablePolytope


class SeedTests(unittest.TestCase):
    def test_no_evaluation_stream_reuse(self):
        for stream in ("design","pool","audit"):
            self.assertGreater(abs(SEEDS["evaluation"]-SEEDS[stream]),6)

    def test_normalized_violation_and_mask(self):
        p = ReliablePolytope(np.vstack([2*np.eye(3),-np.eye(3)]),np.array([2]*3+[1]*3))
        points = np.array([[0.,0,0],[1.,0,0],[1.3,0,0],[-1.6,0,0]])
        np.testing.assert_allclose(distance(points,p),[-1.,0,.3,.6])
        pool = Pool(points,dict(link_lengths=[1]*3,obstacles=[],link_radius=.02))
        pool.add(p)
        np.testing.assert_array_equal(pool.choose(),points[3])
        pool.exclude(points[3])
        np.testing.assert_array_equal(pool.choose(),points[2])
        pool.exclude(points[2])
        self.assertIsNone(pool.choose())

    def test_gap_ownership(self):
        points,ids = path_pool([dict(grid=False),dict(grid=True,path=[[0]*3,[1]*3]),
                                dict(grid=True,path=[[2]*3])])
        np.testing.assert_array_equal(ids,[1,1,2])
        np.testing.assert_array_equal(points[ids==2],[[2]*3])
