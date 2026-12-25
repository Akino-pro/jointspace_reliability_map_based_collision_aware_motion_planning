"""Exercise the standalone map entry points without running a workspace sweep."""
import unittest

import numpy as np

from scripts import spatial_4r_reliability_maps_proposed_method as four
from scripts import spatial_7r_FTW_estimation_ssm as seven
from scripts.ssm_geometry import periodic_bounds, projection_intervals


class ReferenceProjectionTests(unittest.TestCase):
    def project(self, degrees, excluded=()):
        for n, axis, project in [(4, 0, four.find_intersection_points),
                                 (7, 0, seven.find_intersection_points),
                                 (7, 6, seven.find_ip_7th_joint)]:
            q = np.zeros((len(degrees), n, 1))
            q[:, axis, 0] = np.deg2rad(degrees)
            q[list(excluded), 1, 0] = 1
            limits = [[(-np.pi, np.pi)] for _ in range(n)]
            limits[1] = [(-0.5, 0.5)]
            arcs = project(q, limits)
            if n == 4:
                arcs, found = arcs
                self.assertEqual(found, bool(arcs))
            yield np.rad2deg(arcs)

    def test_seam_both_directions_and_reversal(self):
        for trace in ([179.99, -179.99], [-179.99, 179.99], [179.99, -179.99, 179.99]):
            for arcs in self.project(trace):
                np.testing.assert_allclose(arcs, [[-180, -179.99], [179.99, 180]])

    def test_full_turn(self):
        for arcs in self.project([0, 90, 180, -90, 0]):
            np.testing.assert_allclose(arcs, [[-180, 180]])

    def test_excluded_sample_splits_runs(self):
        for arcs in self.project([-30, -20, 0, 10, 20], [2]):
            np.testing.assert_allclose(arcs, [[-30, -20], [10, 20]])

    def test_empty_and_infeasible(self):
        for arcs in [*self.project([]), *self.project([0], [0])]:
            self.assertEqual(arcs.size, 0)

    def test_roll_shift_of_seam_copies(self):
        q = np.zeros((2, 7, 1))
        q[:, 6, 0] = np.deg2rad([179.99, -179.99])
        limits = seven.convert_to_C_dot_A(seven.CA[:6] + [(-np.pi, np.pi)])
        pieces = seven.find_ip_7th_joint(q, limits)
        shifted = seven.extend_ranges(pieces)
        self.assertEqual(len(shifted), 2)
        for lo, hi in shifted:
            bounds = periodic_bounds(seven.CA[6][0] - hi, seven.CA[6][1] - lo)
            np.testing.assert_allclose(np.rad2deg(projection_intervals(*bounds)),
                                       [[-164.01, 13.01]])
