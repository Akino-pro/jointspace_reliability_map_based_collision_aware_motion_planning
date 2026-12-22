import unittest
import numpy as np

from scripts import spatial7R_model as arm
from scripts.spatial7R_iris import build_plant
from scripts.spatial7R_two_stage_gcs_planner import region_bounds
from scripts.planar3R_iris_regions import ReliablePolytope
from scripts.planar3R_ablation_maps import partition_masks


class EqualLinkTests(unittest.TestCase):
    def setUp(self):
        self.addCleanup(arm.select_robot, arm.ROBOT_PARAMETER_SET)
        arm.select_robot("equal")

    def test_geometry_and_symmetry(self):
        np.testing.assert_array_equal(arm.A, np.ones(7))
        np.testing.assert_array_equal(arm.D, np.zeros(7))
        np.testing.assert_allclose(np.rad2deg(arm.ALPHA), [90,-90,90,-90,90,-90,0])
        np.testing.assert_allclose(arm.JOINT_RELIABILITIES, np.full(7,6/7))
        lookup = arm.reliability_lookup()
        for n in range(8):
            values = [v for k,v in lookup.items() if len(k)==n]
            np.testing.assert_allclose(values, values[0])
        arm.select_robot("reference")
        self.assertEqual(arm.PARAMETERS, arm.reference_parameters())
        self.assertEqual(arm.OBSTACLES, arm.default_obstacles())

    def test_locked_rank(self):
        angles = np.random.default_rng(2026).uniform(-np.pi,np.pi,(1000,7))
        jac = np.stack([arm.jacobian(q) for q in angles])
        for j in range(7):
            self.assertTrue(np.all(np.linalg.matrix_rank(np.delete(jac,j,axis=2),tol=1e-8)==6))

    def test_plant(self):
        try:
            import pydrake
        except ImportError:
            self.skipTest("Drake is required")
        obs = [dict(type="sphere",center=[.5,0.,0.],radius=.08)]
        diagram,plant,scene = build_plant(obs)
        context = diagram.CreateDefaultContext()
        pc = plant.GetMyMutableContextFromRoot(context)
        sc = scene.GetMyContextFromRoot(context)
        states = set()
        for q in np.random.default_rng(23).uniform(-np.pi,np.pi,(100,7)):
            plant.SetPositions(pc,q)
            pose = plant.CalcRelativeTransform(pc,plant.world_frame(),plant.GetFrameByName("frame7"))
            np.testing.assert_allclose(pose.GetAsMatrix4(),arm.pose(q),atol=1e-12)
            collision = scene.get_query_output_port().Eval(sc).HasCollisions()
            self.assertEqual(collision,not arm.collision_free(q,obs))
            states.add(collision)
        self.assertEqual(len(states),2)

    def test_local_partition_preserves_cells(self):
        p = ReliablePolytope(np.vstack([np.eye(7),-np.eye(7)]),np.full(14,.25))
        kin = [[(-2.,2.)]] + [[] for _ in range(6)]
        safe = [[(-1.,1.)]] + [[] for _ in range(6)]
        reach = [[[(-.1,.5)]]] + [[[]] for _ in range(6)]
        args = ([p],kin,safe,reach,arm.reliability_lookup())
        full = partition_masks(*args)
        local = partition_masks(*args,parent_bounds=region_bounds,box_limit=2)
        self.assertEqual(len(full),2)
        self.assertEqual(len(local),2)
        for a,b in zip(full,local):
            np.testing.assert_array_equal(a.A,b.A)
            np.testing.assert_array_equal(a.b,b.b)
            self.assertEqual(a.scores,b.scores)

    def test_map_refinement_keeps_envelope_samples(self):
        from scripts.spatial7R_refinement import map_inputs
        from unittest.mock import patch
        original = [np.array([[0.]*7,[.01]*7])]
        before = original[0].copy()
        fine = np.array([[0.]*7,[.001]*7])
        with patch.object(arm,'trace_ssm',return_value=fine) as trace, \
                patch('scripts.spatial7R_refinement.masks') as compute:
            samples,_ = map_inputs([],original,np.eye(4),[],.0025)
            self.assertIs(samples[0],fine)
            np.testing.assert_array_equal(original[0],before)
            self.assertEqual(compute.call_args.kwargs['trace_step'],.0025)
            trace.assert_called_once()
            trace.reset_mock()
            samples,_ = map_inputs([],original,np.eye(4),[],arm.SSM_TRACE_STEP)
            self.assertIs(samples,original)
            trace.assert_not_called()
