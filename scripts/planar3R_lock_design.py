"""Independent lock design for offline selection of nonperiodic 3R covers."""
import hashlib
import json

import numpy as np

from scripts.planar3R_collision import is_collision_free
from scripts.planar3R_merge_audit import overlaps
from scripts.planar3R_post_failure_planner import locked_joint_ik
from scripts.planar3R_recovery_coverage_audit import free_centers

SEED = 721034
PER_STRATUM = 64


def design_locks(start, goal, safe_goals, model, seed=SEED, count=PER_STRATUM):
    """Balance joint IDs and uniform vs start-to-goal interpolated configurations."""
    rng = np.random.default_rng(seed)
    lengths = np.array(model["link_lengths"])
    obs, radius = model["obstacles"], model["link_radius"]
    records = []
    for j in range(3):
        for kind in ("uniform", "interpolation"):
            if kind == "uniform":
                qs = rng.uniform(-np.pi, np.pi, (8192, 3))
            else:
                targets = safe_goals[rng.integers(len(safe_goals), size=8192)]
                qs = start + rng.uniform(0, 1, (8192, 1)) * (targets - start)
            taken = 0
            for q in qs[free_centers(qs, lengths, obs, radius)]:
                solutions, degenerate = locked_joint_ik(goal, j+1, q[j], lengths)
                safe = [x.tolist() for x in solutions if is_collision_free(x, obs, lengths, radius)]
                if degenerate or not safe:
                    continue
                records.append(dict(joint=j+1, kind=kind, q=q.tolist(), goals=safe))
                taken += 1
                if taken == count:
                    break
            if taken != count:
                raise ValueError(f"Insufficient eligible {kind} configurations for joint {j+1}")
    return records


class LockDesign:
    """Precompute membership and edge projections once, then restrict to each subset."""
    def __init__(self, regions, records):
        if not records:
            raise ValueError("Empty design")
        self.digest = hashlib.sha256(json.dumps(records, sort_keys=True).encode()).hexdigest()
        q = np.array([r["q"] for r in records])
        joints = np.array([r["joint"]-1 for r in records])
        angles = q[np.arange(len(q)), joints]
        self.sources = np.array([np.all(q@p.A.T <= p.b+1e-8, axis=1) for p in regions])
        self.targets = np.array([[any(p.contains(x) for x in r["goals"]) for r in records]
                                 for p in regions])
        self.edges = [(i,j,(angles >= lo[joints]) & (angles <= hi[joints]))
                      for i,j,lo,hi in overlaps(regions)]

    def masks(self, ids):
        ids = list(ids)
        index = {i:k for k,i in enumerate(ids)}
        edges = [(index[i],index[j],valid) for i,j,valid in self.edges
                 if i in index and j in index]
        reach = self.targets[ids].copy()
        goal = reach.any(axis=0)
        for _ in range(len(ids)-1):
            old = reach.copy()
            for a,b,valid in edges:
                shared = valid & (reach[a] | reach[b])
                reach[a] |= shared
                reach[b] |= shared
            if np.array_equal(old, reach):
                break
        return goal, (reach & self.sources[ids]).any(axis=0)

    def fractions(self, ids):
        return tuple(float(mask.mean()) for mask in self.masks(ids))
