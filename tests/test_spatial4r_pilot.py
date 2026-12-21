import unittest
from unittest.mock import patch
import numpy as np
from scripts.planar3R_iris_regions import ReliablePolytope
from scripts.spatial4R_pilot import arm, face_edges, partition_masks, overlaps, recovery_intervals
from scripts.spatial4R_pilot_boundary import refine_faces
from scripts.spatial4R_pilot_replay import certify


def box(lo,hi):
    return ReliablePolytope(np.vstack((np.eye(4),-np.eye(4))),np.r_[hi,-np.array(lo)])


class PilotTests(unittest.TestCase):
    def test_fourth_joint_propagation(self):
        ps = [box([-1]*4,[1,1,1,.3]),box([.5,-1,-1,-.2],[2,1,1,1])]
        edges = list(overlaps(ps))
        np.testing.assert_allclose(edges[0][2],[.5,-1,-1,-.2])
        qs = np.array([[1.5,0,0,x] for x in np.linspace(-.1,.6,36)])
        r = recovery_intervals([qs],ps,{},edges,clip=True,free=lambda q:True,step=.025)
        np.testing.assert_allclose(r[3][0],[(-.1,.3)])
        self.assertFalse(r[0][0])

    def test_fourth_joint_scores_and_edges(self):
        kin = [[(-np.pi,np.pi)]]*4
        safe = kin[:3]+[[(0,np.pi)]]
        reach = [[v] for v in safe]
        cells = partition_masks([box([-1]*4,[1]*4)],kin,safe,reach,arm.reliability_lookup([.75]*4))
        self.assertEqual(len(cells),2)
        self.assertLess(cells[0].scores["connected"],cells[1].scores["connected"])
        self.assertEqual(len(face_edges(cells)),2)
        self.assertEqual(face_edges(cells)[0].shift.shape,(4,))

    def test_face_refinement_skips_chart_seam(self):
        ps = [box([-1]*4,[1,1,1,0])]
        b = np.array([[0,0,0,-.01],[0,0,0,.01],[0,0,0,-3.]])
        with patch.object(arm,"refine_ik",side_effect=lambda q,g:q):
            refined = refine_faces(b,ps,None,depth=2)
        self.assertEqual(len(refined),5)
        np.testing.assert_allclose(refined[-2:],b[-2:])

    def test_midsegment_collision_rejected(self):
        a,b = arm.START_CONFIGURATION,arm.GOAL_REFERENCE_CONFIGURATION
        obs = [dict(type="sphere",center=arm.position((a+b)/2).tolist(),radius=.02)]
        self.assertTrue(arm.collision_free(a,obs) and arm.collision_free(b,obs))
        self.assertFalse(certify([a,b],obs))
        self.assertTrue(certify([a,b],[]))


class ExpandedPilotTests(unittest.TestCase):
    def test_expansion_targets_uncovered_samples(self):
        from scripts.spatial4R_expand import seed
        q = np.zeros((5,4))
        q[:,3] = [0,.3,.5,.6,2.]
        chosen = seed(q,np.array([True,False,False,False,False]))
        self.assertIn(chosen[3],[.3,.5,.6])

    def test_direct_preserves_slice_and_cannot_change_lock(self):
        from scripts.spatial4R_pilot_replay import recover
        a = arm.START_CONFIGURATION.copy()
        b = a.copy()
        b[1] += .1
        def failure():
            return dict(success=False,status="no_path_in_iris_coverage",total_seconds=.01,
                        collision_free_ik_solutions=[b.tolist()])
        with patch("scripts.spatial4R_pilot_replay.plan_after_failure",side_effect=lambda *a,**k:failure()):
            self.assertFalse(recover(a,0,arm.position(b),None,[])["success"])
            t = recover(a,0,arm.position(b),None,[],direct=True)
            self.assertEqual(t["status"],"direct_success")
            self.assertFalse(t["slice_success"])
            with self.assertRaises(ValueError):
                recover(a,1,arm.position(b),None,[],direct=True)

    def test_direct_cannot_cross_obstacle(self):
        from scripts.spatial4R_pilot_replay import recover
        a = arm.START_CONFIGURATION.copy()
        b = a.copy()
        b[1] += .5
        obs = [dict(type="sphere",center=arm.position((a+b)/2).tolist(),radius=.02)]
        with patch("scripts.spatial4R_pilot_replay.plan_after_failure",return_value=dict(
                success=False,status="no_path_in_iris_coverage",total_seconds=.01,
                collision_free_ik_solutions=[b.tolist()])):
            t = recover(a,0,arm.position(b),None,obs,direct=True)
            self.assertFalse(t["success"])
