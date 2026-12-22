"""Three recovery masks on a common refinement of IRIS parents."""
from itertools import product

import numpy as np

from scripts.planar3R_bbox_reliability_partition import build_reliability_lookup
from scripts.planar3R_iris_regions import split_iris_regions
from scripts.planar3R_recovery_coverage_audit import free_centers
from scripts.planar3R_ssm_interval_audit import STEP_SIZE, overlaps, recovery_intervals, union
from scripts.ssm_geometry import branch_bounding_box, projection_intervals

METHODS = ("length", "kinematic", "collision", "connected")


def projections(ssms, model):
    """M2 projects whole branches. M3 projects only consecutive safe runs."""
    kin, safe = [[] for _ in range(3)], [[] for _ in range(3)]
    for points in ssms:
        for j, pair in enumerate(branch_bounding_box(points)):
            kin[j].extend(projection_intervals(*pair))
        valid = free_centers(points, np.asarray(model["link_lengths"]),
                             model["obstacles"], model["link_radius"])
        indices = np.flatnonzero(valid)
        if not len(indices):
            continue
        jumps = np.linalg.norm(np.diff(points, axis=0), axis=1) > 2*STEP_SIZE
        gaps = (np.diff(indices) != 1) | jumps[indices[:-1]]
        for run in np.split(indices, np.flatnonzero(gaps)+1):
            for j, col in enumerate(points[run].T):
                safe[j].append((col.min(), col.max()))
    return [[union(axis) for axis in group] for group in (kin, safe)]


def common_regions(parents, ssms, model, reliabilities):
    lookup = build_reliability_lookup(*reliabilities)
    kin, safe = projections(ssms, model)
    reach = recovery_intervals(ssms, parents, model, list(overlaps(parents)), clip=True)
    return partition_masks(parents, kin, safe, reach, lookup)


def partition_masks(parents, kin, safe, reach, lookup, box_limit=None, *, parent_bounds=None):
    """Refine parents at all changes of three joint masks in the same chart."""
    children = []
    for i, parent in enumerate(parents):
        axes = []
        bounds = parent_bounds(parent) if parent_bounds is not None else None
        for j in range(len(kin)):
            spans = (kin[j], safe[j], reach[j][i])
            cuts = sorted({-np.pi, np.pi, *(v for ranges in spans for a,b in ranges
                                           if b-a > 1e-10 for v in (a,b))})
            # Keep the original cell boundaries. Only discard intervals disjoint
            # from the outward-rounded LP projection of this IRIS parent.
            if bounds is not None:
                lo, hi = bounds[j]
                left = max(0, np.searchsorted(cuts, lo)-1)
                right = np.searchsorted(cuts, hi, side="right")+1
                cuts = cuts[left:right]
            axes.append([(a,b,tuple(any(lo <= (a+b)/2 <= hi for lo,hi in ranges)
                                    for ranges in spans)) for a,b in zip(cuts,cuts[1:])])
        if box_limit is not None and np.prod([len(axis) for axis in axes]) > box_limit:
            raise ValueError("Candidate box budget exceeded")
        boxes = []
        for cell in product(*axes):
            masks = [frozenset(j+1 for j,x in enumerate(cell) if x[2][k]) for k in range(3)]
            if not masks[2] <= masks[1] <= masks[0]:
                raise ValueError("Non-nested joint projections")
            values = dict(zip(METHODS[1:], (lookup[m] for m in masks)))
            boxes.append(dict(lower=[x[0] for x in cell], upper=[x[1] for x in cell],
                              reliability=values["connected"], values=values))
        for child in split_iris_regions([parent], boxes):
            child.parent_index = i
            child.scores = boxes[child.partition_index]["values"]
            children.append(child)
    unique = {}
    for c in children:
        key = (c.A.tobytes(), c.b.tobytes(), tuple(c.scores.values()))
        if key not in unique:
            c.parents = set()
            unique[key] = c
        unique[key].parents.add(c.parent_index)
    return list(unique.values())


def face_edges(regions):
    """Within a parent use face neighbors, across parents require volume overlap."""
    from scripts.periodic_graph import RegionEdge
    from scripts.planar3R_iris_regions import interior_point
    from scipy.optimize import linprog
    dim = regions[0].A.shape[1] if regions else 3
    upper = np.array([p.b[-2*dim:-dim] for p in regions])
    lower = np.array([-p.b[-dim:] for p in regions])
    edges = []
    for i,p in enumerate(regions):
        widths = np.minimum(upper[i],upper)-np.maximum(lower[i],lower)
        for k in np.flatnonzero(np.all(widths[i+1:]>=0,axis=1))+i+1:
            k = int(k)
            q = regions[k]
            A, b = np.vstack([p.A,q.A]), np.r_[p.b,q.b]
            if p.parents & q.parents:
                if np.count_nonzero(widths[k]==0) != 1:
                    continue
                lp = linprog(np.zeros(dim),A_ub=A,b_ub=b,bounds=(None,None),method="highs")
                if lp.status == 2:
                    continue
                if not lp.success:
                    raise RuntimeError(lp.message)
            elif np.any(widths[k]<=0) or interior_point(A,b) is None:
                continue
            edges.extend([RegionEdge(i,k,np.zeros(dim)), RegionEdge(k,i,np.zeros(dim))])
    return edges
