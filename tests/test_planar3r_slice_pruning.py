import unittest

import numpy as np

from scripts.planar3R_post_failure_planner import LockedSlice
from scripts.planar3R_slice_pruning import maximal_regions, prune_edges, segment_covered


def box(x0,x1,y0=-1,y1=1):
    return LockedSlice(np.vstack((np.eye(2),-np.eye(2))), np.array([x1,y1,-x0,-y0]))


class SliceTests(unittest.TestCase):
    def test_union(self):
        a,b = np.array([-1.,0]),np.array([1.,0])
        self.assertTrue(segment_covered([box(0,1),box(-1,0)],a,b))
        self.assertFalse(segment_covered([box(-1,-1e-5),box(0,1)],a,b))
        self.assertFalse(segment_covered([box(-1,1,.1,1)],a,b))

    def test_containment(self):
        ps = maximal_regions([box(0,.5),box(0,1),box(-1,.1),box(0,1)])
        self.assertEqual(len(ps),2)
        self.assertTrue(segment_covered(ps,np.array([-1.,0]),np.array([1.,0])))

    def test_overlap_witness(self):
        edges = [(i,j) for i in range(3) for j in range(3) if i!=j]
        retained = prune_edges([box(-2,1),box(-1,2),box(-1,1,-2,2)],edges)
        self.assertEqual(set(retained),{(0,2),(2,0),(1,2),(2,1)})
        self.assertEqual(prune_edges([box(-2,1),box(-1,2),box(-2,2,0,2)],edges),edges)
