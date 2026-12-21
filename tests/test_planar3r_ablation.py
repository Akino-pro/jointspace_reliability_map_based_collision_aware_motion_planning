import unittest
from unittest.mock import patch

import numpy as np

from scripts.planar3R_ablation_maps import projections, common_regions, face_edges, STEP_SIZE
from scripts.planar3R_ablation_audit import score
from scripts.planar3R_iris_regions import ReliablePolytope


def box(lo, hi, parent):
    p = ReliablePolytope(np.vstack([np.eye(3),-np.eye(3)]),np.r_[hi,-np.asarray(lo)])
    p.parents = {parent}
    return p


class AblationTests(unittest.TestCase):
    def test_unsafe_gap(self):
        points = np.zeros((5,3))
        points[:,0] = np.arange(5)*STEP_SIZE
        model = dict(link_lengths=[1]*3,obstacles=[],link_radius=.01)
        with patch("scripts.planar3R_ablation_maps.free_centers",
                   return_value=np.array([True,True,False,True,True])):
            kin,safe = projections([points],model)
        self.assertEqual(len(kin[0]),1)
        self.assertEqual(len(safe[0]),2)
        self.assertFalse(any(a<=2*STEP_SIZE<=b for a,b in safe[0]))

    def test_face_or_volume(self):
        ps = [box([0,0,0],[1,1,1],0),box([1,0,0],[2,1,1],0),
              box([1,1,0],[2,2,1],0),box([0,0,0],[.5,.5,.5],1)]
        edges = set(face_edges(ps))
        self.assertEqual(edges,{(0,1),(1,0),(1,2),(2,1),(0,3),(3,0)})

    def test_shared_refinement(self):
        p = box([-1]*3,[1]*3,0)
        ks = [[(-1.,1.)]]*3
        ss = [[(0.,1.)]]*3
        reach = [[[(.5,1.)]]]*3
        with patch("scripts.planar3R_ablation_maps.projections",return_value=(ks,ss)), \
             patch("scripts.planar3R_ablation_maps.recovery_intervals",return_value=reach):
            cells = common_regions([p],[],{},(2/3,)*3)
        self.assertEqual(len(cells),27)
        c, = [c for c in cells if c.contains([.75,.25,-.25])]
        np.testing.assert_allclose(list(c.scores.values()),[1,.8,.6])

    def test_reference_metrics(self):
        rows = [dict(m=a,grid=b) for a,b in [(1,1),(1,0),(0,1),(0,0)]]
        self.assertEqual(score(rows,"m")["f1"],.5)
