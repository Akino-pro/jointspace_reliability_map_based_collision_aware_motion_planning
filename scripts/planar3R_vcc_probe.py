"""One-round VCC smoke test only. No benchmark checkpoints written."""
import sys
from pathlib import Path
import numpy as np
from pydrake.common import Parallelism, RandomGenerator
from pydrake.geometry import CollisionFilterDeclaration, GeometrySet
from pydrake.planning import (IrisFromCliqueCoverOptions, IrisInConfigurationSpaceFromCliqueCover,
                              IrisNp2Options, IrisZoOptions, RobotDiagramBuilder, SceneGraphCollisionChecker)
from scripts.planar3R_drake_iris import make_planar3r_urdf
from scripts.planar3R_iris_regions import load_iris_checkpoint
from scripts.planar3R_collision import is_collision_free


def make_checker(model):
    if model["self_collision"] or model["geometry_version"] != 2:
        raise ValueError("Expected the frozen planar 3R collision model")
    builder = RobotDiagramBuilder(time_step=0.)
    plant = builder.plant()
    urdf = make_planar3r_urdf(model["link_lengths"], model["obstacles"], model["link_radius"])
    robot, = builder.parser().AddModelsFromString(urdf, "urdf")
    plant.WeldFrames(plant.world_frame(), plant.GetFrameByName("base", robot))
    plant.Finalize()
    ids = [g for i in range(1, 4) for g in plant.GetCollisionGeometriesForBody(
        plant.GetBodyByName(f"link{i}", robot))]
    builder.scene_graph().collision_filter_manager().Apply(
        CollisionFilterDeclaration().ExcludeWithin(GeometrySet(ids)))
    return SceneGraphCollisionChecker(model=builder.Build(), robot_model_instances=[robot],
         edge_step_size=0.02, implicit_context_parallelism=Parallelism(1))


def probe(name, backend):
    _, meta = load_iris_checkpoint(Path("results/planar3r/obstacle_benchmark")/(name+".npz"))
    model = meta["model"]
    checker = make_checker(model)
    qs = np.random.default_rng(31000).uniform(-np.pi, np.pi, (500, 3))
    mask = np.array([checker.CheckConfigCollisionFree(q) for q in qs])
    analytic = np.array([is_collision_free(q, model["obstacles"], link_radius=model["link_radius"])
                         for q in qs])
    if np.any(mask & ~analytic) or mask.all() or not mask.any():
        raise RuntimeError("Unexpected robot/obstacle filter or geometry")
    opt = IrisFromCliqueCoverOptions()
    opt.iteration_limit = 1
    opt.parallelism = Parallelism(1)
    opt.num_points_per_visibility_round = 35
    inflation = {"np2": IrisNp2Options, "zo": IrisZoOptions}[backend]()
    common = inflation.sampled_iris_options
    common.max_iterations = 1
    common.configuration_space_margin = .02
    common.parallelism = Parallelism(1)
    opt.iris_options = inflation
    sets = IrisInConfigurationSpaceFromCliqueCover(checker, opt, RandomGenerator(31000), [])
    if not sets:
        raise RuntimeError("No regions returned")
    print(name, backend, len(sets), "regions; conservative differences", sum(analytic & ~mask))


if __name__ == "__main__":
    probe(*sys.argv[1:])
