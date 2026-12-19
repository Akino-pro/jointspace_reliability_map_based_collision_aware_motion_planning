"""SSM regressions for the workspace map and joint-space planners."""

import unittest
from unittest.mock import patch

import numpy as np

from scripts import planar3R_two_point_ssm_views as planar
from scripts import planar3R_reliability_maps_proposed_method as workspace
from scripts import spatial4R_model
from scripts.planar3R_gcs_planner import reliability_region_sets_for_workspace_point
from scripts.planar3R_iris_regions import ReliablePolytope
from scripts.spatial4R_two_stage_gcs_planner import reliability_regions_for_branches
from scripts.spatial7R_two_stage_gcs_planner import local_reliability_regions
from scripts.ssm_geometry import branch_bounding_box, in_projection


class PeriodicProjectionTests(unittest.TestCase):
    def test_seam_and_complete_turn(self):
        t = np.linspace(0, 2 * np.pi, 100)
        branch = planar.wrap_to_pi(np.column_stack((t, np.pi + 0.1 * np.sin(t))))
        full, seam = branch_bounding_box(branch)
        np.testing.assert_allclose(full, [-np.pi, np.pi])
        self.assertFalse(in_projection(0, seam))
        self.assertTrue(in_projection(3.12, seam))
        self.assertTrue(in_projection(-3.12, seam))

    def test_planar_partition_excludes_impossible_shoulder_lock(self):
        result, = reliability_region_sets_for_workspace_point(-2, 0)
        for q1, expected in [(0., False), (3., True), (-3., True)]:
            point = np.array([q1, 0., 0.])
            cell, = [c for c in result["regions"] if np.all(c["lower"] < point)
                     and np.all(point < c["upper"])]
            self.assertEqual(1 in cell["F"], expected)

    def test_spatial_partition_does_not_fill_seam_gap(self):
        q = np.array([3.13, .6, -.8, .9])
        branch = spatial4R_model.trace_ssm(q, spatial4R_model.position(q))
        raw, _ = reliability_regions_for_branches([branch])
        for cell in raw:
            if cell["lower"][0] < 0 < cell["upper"][0]:
                self.assertNotIn(1, cell["F"])
        self.assertTrue(any(1 in cell["F"] for cell in raw))

    def test_seven_joint_local_partition(self):
        branch = np.array([[3.1] + [-.5]*6, [-3.1] + [.5]*6])
        parent = ReliablePolytope(np.vstack((np.eye(7), -np.eye(7))), np.full(14, .1))
        regions, _ = local_reliability_regions([parent], [branch])
        from scripts.spatial7R_model import reliability_lookup
        self.assertAlmostEqual(regions[0].reliability, reliability_lookup()[frozenset(range(2, 8))])

    def test_regular_and_near_boundary_traces(self):
        for goal in [(.5, .5), (1.5, 1.5), (2.99, 0.)]:
            branches = planar.compute_ssms_for_target(*goal)
            self.assertEqual(len(branches), 2 if goal == (.5, .5) else 1)
            for branch in branches:
                np.testing.assert_allclose(branch[0], branch[-1])
                for q in branch:
                    position = planar.forward_kinematics_3R(q[:, None], planar.L)
                    self.assertLess(np.linalg.norm(position.ravel() - goal), 1e-8)

    def test_singular_targets(self):
        self.assertIsNone(planar.trace_ssm(np.zeros((3, 1)), np.array([[3.], [0.]])))
        np.testing.assert_allclose(planar.compute_ssms_for_target(3., 0.), [[[0., 0., 0.]]])
        families = planar.compute_ssms_for_target(1., 0.)
        self.assertEqual(len(families), 3)
        for branch in families:
            for q in branch[::20]:
                position = planar.forward_kinematics_3R(q[:, None], planar.L)
                np.testing.assert_allclose(position.ravel(), [1, 0], atol=1e-10)

    def test_periodic_segment_duplicate(self):
        branch = np.array([[3.14, 0, 0], [-3.14, 0, 0]])
        self.assertTrue(planar.is_duplicate_ssm_start([np.pi, 0, 0], [branch]))
        self.assertFalse(planar.is_duplicate_ssm_start([0, 0, 0], [branch]))

    def test_workspace_retry_and_shifted_j1(self):
        limits = [[-.1, .1], [-np.pi, np.pi], [-np.pi, np.pi]]
        with patch.object(planar, "sample_ik", side_effect=[None, np.zeros((3, 1))]) as ik, \
                patch.object(planar, "trace_ssm", return_value=np.array([[.5, 0., 0.], [1., 0., 0.]])), \
                patch.object(workspace, "max_ssm", 1):
            _, ranges, flags, points = workspace.compute_beta_range(2., 0., planar.L, limits)
        self.assertEqual(ik.call_count, 2)
        np.testing.assert_allclose(ranges[0], [[-.9, -.6]])
        self.assertFalse(flags[0])
        self.assertEqual(len(points), 2)
        np.testing.assert_allclose(workspace.base_rotation_ranges(
            [[-np.pi, -3.], [3., np.pi]], [3.05, 3.1]), [[3.1 - 2*np.pi + 3., .05]])
