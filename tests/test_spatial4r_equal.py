import unittest
import numpy as np
from scripts.spatial4R_equal import scene,arm
from scripts.spatial4R_iris import build_plant
from scripts.summarize_spatial4R_equal import paired


class EqualTests(unittest.TestCase):
    def setUp(self):
        self.addCleanup(arm.select_robot,arm.ROBOT_PARAMETER_SET)
        arm.select_robot("equal")

    def test_dh(self):
        np.testing.assert_array_equal(arm.A,[1,1,1,1])
        np.testing.assert_array_equal(arm.D,[0,0,0,1])
        np.testing.assert_allclose(np.rad2deg(arm.ALPHA),[90,-60,-90,0])
        np.testing.assert_allclose(arm.JOINT_RELIABILITIES,[.75]*4)
        self.assertEqual(arm.OBSTACLES,arm.midpoint_obstacles())

    def test_drake(self):
        for i in range(4):
            q,obs = scene(i)
            self.assertTrue(arm.validate_path(q,obs)[0])
            diagram,plant,sg=build_plant(obs)
            ctx=diagram.CreateDefaultContext()
            pc=plant.GetMyMutableContextFromRoot(ctx)
            gc=sg.GetMyContextFromRoot(ctx)
            for x in np.vstack((q,np.random.default_rng(5).uniform(-np.pi,np.pi,(100,4)))):
                plant.SetPositions(pc,x)
                T=plant.CalcRelativeTransform(pc,plant.world_frame(),plant.GetFrameByName("frame4"))
                np.testing.assert_allclose(T.GetAsMatrix4(),arm.kinematics(x)[0],atol=1e-12)
                self.assertEqual(not sg.get_query_output_port().Eval(gc).HasCollisions(),arm.collision_free(x,obs))

    def test_per_task_comparison(self):
        d=dict(trials_per_method=40,length=14,kinematic=15,collision=16,connected=16,
               length_rad=1.,kinematic_rad=1.2,collision_rad=1.1,connected_rad=1.3)
        a=paired([d,dict(d,connected=15)])
        self.assertEqual(a["vs_collision"]["losses"],1)
        self.assertEqual(a["vs_kinematic"]["ties"],1)
        self.assertAlmostEqual(a["mean_length_increase_pct"],30)
