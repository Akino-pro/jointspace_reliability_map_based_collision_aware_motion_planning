import unittest
from unittest.mock import patch
from types import SimpleNamespace

import numpy as np
from scipy.optimize import linprog

from scripts.planar3R_iris_regions import ReliablePolytope, polytope_adjacency
from scripts.planar3R_ssm_interval_audit import propagate, recovery_intervals


def box(lo, hi):
    return ReliablePolytope(np.vstack((np.eye(3),-np.eye(3))), np.r_[hi,-np.array(lo)])


class TestLockedConnectivity(unittest.TestCase):
    def test_gaps_across_alternate_routes(self):
        edges = [(0,1,[0],[2]), (1,3,[1],[4]), (0,2,[3],[6]), (2,3,[2],[5])]
        reach = propagate([[],[],[],[(0,7)]], edges, 0)
        self.assertEqual(reach[0], [(1,2),(3,5)])

    def test_no_bridge_at_pi(self):
        points = np.array([[3.14,0,0],[-3.14,0,0]])
        reach = recovery_intervals([points], [box([-3.15]*3,[3.15]*3)],
                                   dict(obstacles=[],link_radius=0.), [], clip=True)
        self.assertEqual(reach[0][0], [(-3.14,-3.14),(3.14,3.14)])

    def test_local_chord_cut(self):
        points = np.array([[0.,0.,0.],[.01,0.,0.]])
        reach = recovery_intervals([points], [box([.002,-1,-1],[.008,1,1])],
                                   dict(obstacles=[],link_radius=0.), [], clip=True)
        np.testing.assert_allclose(reach[0][0], [[.002,.008]])

    def test_unknown_lp_retry(self):
        first = box([0]*3,[1]*3)
        for start in (1.,1.2):
            second = box([start]*3,[2]*3)
            def retry(c, **kwargs):
                if len(c)==3:
                    return SimpleNamespace(success=False, message="Unknown")
                return linprog(c, **kwargs)
            with patch("scripts.planar3R_iris_regions.linprog", side_effect=retry):
                self.assertEqual(len(polytope_adjacency([first,second],broad_phase=False)),
                                 2 if start==1 else 0)
