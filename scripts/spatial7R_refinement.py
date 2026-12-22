"""Refine map samples without changing the nominal SSM envelope seeds."""
from scripts import spatial7R_model as arm
from scripts.spatial4R_pilot import masks


def map_inputs(parents, branches, goal, obstacles, step):
    if step != arm.SSM_TRACE_STEP:
        branches = [arm.trace_ssm(b[0], goal, step=step, max_steps=16000) for b in branches]
        if any(b is None for b in branches):
            raise RuntimeError("A frozen SSM branch did not close")
    return branches, masks(parents, branches, obstacles, model=arm, trace_step=step)
