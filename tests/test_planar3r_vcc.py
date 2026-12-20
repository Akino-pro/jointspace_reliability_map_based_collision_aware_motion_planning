import importlib.util
import unittest

import numpy as np

from scripts.planar3R_iris_regions import ReliablePolytope


def box(lo, hi):
    return ReliablePolytope(np.vstack([np.eye(3), -np.eye(3)]), np.r_[hi, -np.array(lo)])


@unittest.skipUnless(importlib.util.find_spec("pydrake"), "Requires Drake")
class VccTests(unittest.TestCase):
    def test_coverage_union_including_boundary(self):
        from scripts.planar3R_vcc_batch import covered
        regions = [box([0]*3, [1]*3), box([2]*3, [3]*3)]
        qs = np.array([[1, 0, 0], [1, 2, 1], [2, 2, 2]])
        self.assertEqual(covered(regions, qs).tolist(), [True, False, True])
        self.assertFalse(covered([], qs).any())

    def test_slice_connectivity_and_winding(self):
        from scripts.planar3R_vcc_audit import lock_counts
        q = [0.5, 0.5, 0.5]
        t = dict(failed_joint=1, planning_chart_configuration=q,
                 angle_winding_offsets=[0, 2*np.pi, 0],
                 collision_free_ik_solutions=[[0.5, 2*np.pi+2.5, 0.5]])
        scene = dict(methods=dict(reliability=dict(recovery=[t,{}])))
        r = [box([0,0,0], [1,1,1]), box([0,2,0], [1,3,1])]
        self.assertEqual(lock_counts(r, scene), (1,0))
        r.append(box([0.6,0,0], [1,3,1]))
        self.assertEqual(lock_counts(r, scene), (1,0))
        r.append(box([0,0.9,0], [1,2.1,1]))
        self.assertEqual(lock_counts(r, scene), (1,1))

    def test_vectorized_collision_matches_planner(self):
        from scripts.planar3R_vcc_batch import NP, PILOTS, load_iris_checkpoint
        from scripts.planar3R_recovery_coverage_audit import free_centers
        from scripts.planar3R_collision import is_collision_free
        qs = np.random.default_rng(63).uniform(-np.pi, np.pi, (1000,3))
        for scene in PILOTS:
            model = load_iris_checkpoint(NP/f"{scene}.npz")[1]["model"]
            args = model["obstacles"], model["link_radius"]
            scalar = [is_collision_free(q,args[0],link_radius=args[1]) for q in qs]
            np.testing.assert_array_equal(free_centers(qs,np.ones(3),*args),scalar)

    def test_model_guard(self):
        from scripts.planar3R_vcc_probe import make_checker
        with self.assertRaises(ValueError):
            make_checker(dict(self_collision=True, geometry_version=2))


class AuditTests(unittest.TestCase):
    def test_inset_preserves_chart_and_scales_normals(self):
        from scripts.planar3R_vcc_inset import inset_region
        p = box([-np.pi]*3, [1, np.pi, 1])
        p.A[0] *= 3
        p.b[0] *= 3
        q = inset_region(p, 0.04)
        np.testing.assert_allclose(q.b, [2.88,np.pi,0.96,np.pi,np.pi,np.pi])
        self.assertEqual(p.b[0], 3)
        self.assertIsNone(inset_region(box([0]*3,[0.01]*3), 0.04))

    def test_segment_with_free_endpoints_crosses_obstacle(self):
        from scripts.planar3R_saved_path_audit import check
        model = dict(link_lengths=[1,1,1],link_radius=.02,
                     obstacles=[dict(type="circle", center=[.5,0], radius=.1)])
        self.assertEqual(check([[-1,0,0],[1,0,0]],model),"uncertified_segment")
        self.assertEqual(check([[1,0,0],[2,0,0]],model),"passed")
        self.assertEqual(check([[0,0,0]],model),"collision_at_waypoint")


@unittest.skipUnless(importlib.util.find_spec("pydrake"), "Requires Drake")
class GuidedTests(unittest.TestCase):
    def test_matched_seeds_ignore_method_results(self):
        import json
        from scripts.planar3R_vcc_guided import FROZEN, NP, targets, load_iris_checkpoint
        from scripts.planar3R_collision import link_points, is_collision_free
        scene = json.loads((FROZEN/"rectangle_passage_01.json").read_text())
        model = load_iris_checkpoint(NP/"rectangle_passage_01.npz")[1]["model"]
        _, seeds = targets(scene, model)
        _, repeat = targets(dict(start=scene["start"], goal=scene["goal"]), model)
        np.testing.assert_array_equal(seeds, repeat)
        self.assertEqual(seeds.shape, (4,3))
        for q in seeds[:3]:
            np.testing.assert_allclose(link_points(q)[-1], scene["goal"], atol=1e-7)
        for q in seeds:
            self.assertTrue(is_collision_free(q, model["obstacles"], link_radius=model["link_radius"]))

    def test_select_requires_bridge_and_start(self):
        from scripts.planar3R_vcc_guided import select
        regions = [box([0,0,0],[1,1,1]), box([2,0,0],[3,1,1]),
                   box([.9,0,0],[2.1,1,1]), box([5,0,0],[6,1,1])]
        goals = np.array([[2.5,.5,.5]])
        samples = np.array([[5.5,.5,.5],[1,.5,.5]])
        self.assertEqual(select(regions,[.5]*3,goals,samples,3,{2}),[0,1,2])
        with self.assertRaises(ValueError):
            select(regions,[.5]*3,goals,samples,2,{2})
        with self.assertRaises(ValueError):
            select(regions,[-1]*3,goals,samples,3,{2})

    def test_subset_filter_rejects_oversized_candidate(self):
        from scripts.planar3R_vcc_guided import select
        regions = [box([0]*3,[1]*3), box([.8,0,0],[3,1,1]), box([.9,0,0],[2,1,1])]
        goals = np.array([[1.5,.5,.5]])
        samples = np.array([[2.5,.5,.5],[1.5,.5,.5]])
        seen = []
        def accept(ids):
            seen.append(ids)
            return 1 not in ids
        self.assertEqual(select(regions,[.5]*3,goals,samples,2,{1,2},accept),[0,2])
        self.assertEqual(seen,[(0,1),(0,2)])

    def test_named_pilot_rejects_unknown_and_repeated_scenes(self):
        from contextlib import redirect_stderr
        from io import StringIO
        from unittest.mock import patch
        from tempfile import TemporaryDirectory
        from scripts.planar3R_equal_failure_benchmark import main
        from scripts.planar3R_vcc_guided import FROZEN
        with TemporaryDirectory() as out:
            for args in (["--scenes","unknown"], ["--scenes","circle_direct_01","circle_direct_01"],
                         ["--scenes","circle_direct_01","--limit","2"]):
                with patch("sys.argv",["pilot","--source",str(FROZEN),"--output",out,*args]), redirect_stderr(StringIO()):
                    with self.assertRaises(SystemExit) as error:
                        main()
                    self.assertEqual(error.exception.code,2)


@unittest.skipUnless(importlib.util.find_spec("pydrake"), "Requires Drake")
class LockDesignTests(unittest.TestCase):
    def test_projected_edge_requires_correct_lock_and_selected_bridge(self):
        from scripts.planar3R_lock_design import LockDesign
        regions = [box([0,0,0],[1,1,1]), box([0,2,0],[1,3,1]), box([.6,.9,0],[1,2.1,1])]
        design = LockDesign(regions,[dict(q=[a,.5,.5],joint=1,goals=[[a,2.5,.5]]) for a in (.3,.8)])
        self.assertEqual(design.fractions([0,1]), (1.,0.))
        self.assertEqual(design.fractions([0,1,2]), (1.,.5))
        self.assertEqual(design.fractions([2,0]), (0.,0.))
        self.assertEqual(design.fractions([1,2]), (1.,0.))

    def test_balanced_independent_design(self):
        import json
        from collections import Counter
        from scripts.planar3R_lock_design import design_locks
        from scripts.planar3R_vcc_guided import NP, FROZEN, targets, load_iris_checkpoint
        from scripts.planar3R_collision import link_points, is_collision_free
        d = json.loads((FROZEN/"circle_direct_01.json").read_text())
        model = load_iris_checkpoint(NP/"circle_direct_01.npz")[1]["model"]
        goals,_ = targets(d,model)
        args = (np.array(d["start"]),d["goal"],goals,model)
        locks = design_locks(*args,count=4)
        self.assertEqual(locks,design_locks(*args,count=4))
        self.assertNotEqual(locks,design_locks(*args,count=4,seed=1337))
        counts = Counter((r["joint"],r["kind"]) for r in locks)
        self.assertEqual(len(counts),6)
        self.assertEqual(set(counts.values()),{4})
        for r in locks:
            j = r["joint"]-1
            self.assertTrue(r["goals"])
            for q in r["goals"]:
                self.assertAlmostEqual(q[j],r["q"][j])
                np.testing.assert_allclose(link_points(q)[-1],d["goal"],atol=1e-7)
            for q in [r["q"],*r["goals"]]:
                self.assertTrue(is_collision_free(q,model["obstacles"],link_radius=model["link_radius"]))

    def test_connected_selection_excludes_isolated_volume(self):
        from scripts.planar3R_vcc_guided import select
        regions = [box([0]*3,[1]*3),box([.9,0,0],[1.2,1,1]),box([2]*3,[3]*3)]
        goals = np.array([[.5]*3])
        samples = np.array([[2.5]*3,[2.3]*3,[1.1,.5,.5]])
        args = regions, [.1]*3, goals, samples, 2, {0}
        self.assertEqual(select(*args), [0,2])
        self.assertEqual(select(*args, require_connected=True), [0,1])


@unittest.skipUnless(importlib.util.find_spec("pydrake"), "Requires Drake")
class BridgeTests(unittest.TestCase):
    def test_axis_intersection_and_parallel_exclusion(self):
        from scripts.planar3R_vcc_bridge import axis_interval
        p = box([-.3,-.5,0],[.7,.5,1])
        low,high,ok = axis_interval(p,np.array([[4,0,.5],[0,.7,.5]]),0)
        np.testing.assert_allclose(low,-.3)
        np.testing.assert_allclose(high,.7)
        self.assertEqual(ok.tolist(),[True,False])

    def test_first_link_separation(self):
        from scripts.planar3R_vcc_bridge import first_link_barrier
        model = dict(link_lengths=[1,1,1],link_radius=.02,
                     obstacles=[dict(type="circle",center=[.7,0],radius=.1)])
        left = [box([-2,-1,-1],[-.5,1,1])]
        right = [box([.5,-1,-1],[2,1,1])]
        self.assertIsNotNone(first_link_barrier(right,left,model))
        self.assertIsNone(first_link_barrier(left,left,model))
        model["obstacles"][0]["center"] = [1.5,0]
        self.assertIsNone(first_link_barrier(left,right,model))

    def test_full_box_check_rejects_hidden_collision(self):
        from scripts.planar3R_vcc_bridge import certified_box
        model = dict(link_lengths=[1,1,1],link_radius=.02,
                     obstacles=[dict(type="circle",center=[.5,0],radius=.05)])
        self.assertFalse(certified_box(np.array([-.2,-.1,-.1]),np.array([1,.1,.1]),model))
        self.assertTrue(certified_box(np.array([1.,0,0]),np.array([2.,.1,.1]),model))
        self.assertFalse(certified_box(np.zeros(3),np.array([4.,1,1]),model))
