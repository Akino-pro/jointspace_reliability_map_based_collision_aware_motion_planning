"""Offline, nonperiodic bridge search. Preserve the original convex parents."""
import argparse
import hashlib
import json
import time
from itertools import combinations, product
from pathlib import Path

import networkx as nx
import numpy as np
from scipy.optimize import linprog

from scripts.planar3R_collision import segment_intersects_obstacle
from scripts.planar3R_iris_regions import (ReliablePolytope, interior_point, load_iris_checkpoint,
                                          polytope_adjacency, save_iris_checkpoint)
from scripts.planar3R_lock_design import LockDesign
from scripts.planar3R_obstacle_benchmark import write_json
from scripts.planar3R_recovery_coverage_audit import free_centers
from scripts.planar3R_vcc_batch import PILOTS, NP

SEED = 812071
STRIDE = 0.025


def axis_interval(region, samples, axis):
    """Clip parallel lines to Ax <= b. The sample's axial coordinate is ignored."""
    active = [j for j in range(3) if j != axis]
    c = region.A[:,axis]
    rhs = region.b - samples[:,active] @ region.A[:,active].T
    pos, neg = c > 1e-12, c < -1e-12
    lower = np.max(rhs[:,neg]/c[neg],axis=1,initial=-np.pi)
    upper = np.min(rhs[:,pos]/c[pos],axis=1,initial=np.pi)
    valid = (rhs[:,~(pos|neg)] >= 0).all(axis=1) & (upper-lower > 2*STRIDE)
    return lower, upper, valid


def first_link_barrier(left, right, model):
    """A blocked q1 plane between both components precludes a nonperiodic bridge."""
    def bound(group, sign):
        values = []
        for p in group:
            lp = linprog([sign,0,0],p.A,p.b,bounds=(None,None))
            if not lp.success:
                raise ValueError(lp.message)
            values.append(lp.fun)
        return sign*min(values)
    for a,b in ((left,right),(right,left)):
        lo,hi = bound(a,-1),bound(b,1)
        if hi-lo <= 1e-7:
            continue
        for angle in np.linspace(lo,hi,257)[1:-1]:
            tip = model["link_lengths"][0]*np.array([np.cos(angle),np.sin(angle)])
            for obstacle in model["obstacles"]:
                if segment_intersects_obstacle(np.zeros(2),tip,obstacle,model["link_radius"]):
                    return dict(left_max=lo,right_min=hi,blocked_angle=float(angle))
    return None


def certified_box(lo, hi, model, max_depth=24):
    """Certify all subboxes using a link displacement bound, reject on uncertainty."""
    lengths = np.array(model["link_lengths"])
    lever = np.cumsum(lengths[::-1])[::-1]
    obs, radius = model["obstacles"], model["link_radius"]
    centers = np.array([(lo+hi)/2])
    half = (hi-lo)/2
    if not (np.isfinite(half).all() and (half>0).all() and (lo>=-np.pi).all() and (hi<=np.pi).all()):
        return False
    for _ in range(max_depth+1):
        bound = float(lever@half) + 1e-9
        centers = centers[~free_centers(centers,lengths,obs,radius+bound)]
        if not len(centers):
            return True
        if len(centers)>32768 or not free_centers(centers,lengths,obs,radius).all():
            return False
        j = np.argmax(half*lever)
        half[j] /= 2
        delta = np.eye(3)[j]*half[j]
        centers = np.vstack([centers-delta,centers+delta])
    return False


def candidate_lines(regions, pairs, model):
    rng = np.random.default_rng(SEED)
    lengths = np.array(model["link_lengths"])
    for axis in range(3):
        samples = rng.uniform(-np.pi,np.pi,(4096,3))
        bounds = [axis_interval(p,samples,axis) for p in regions]
        for i,k in pairs:
            a,b,first = bounds[i]
            c,d,second = bounds[k]
            valid = first & second & ((b<c)|(d<a))
            lo = np.minimum(b,d)[valid]-STRIDE
            hi = np.maximum(a,c)[valid]+STRIDE
            points = samples[valid]
            for start in range(0,len(points),512):
                s = slice(start,start+512)
                path = np.tile(points[s],(65,1,1))
                path[:,:,axis] = np.linspace(lo[s],hi[s],65)
                safe = free_centers(path,lengths,model["obstacles"],model["link_radius"]+.025).all(axis=0)
                for x,y in zip(path[0,safe],path[-1,safe]):
                    yield i,k,axis,x.copy(),y.copy()


def bridge(regions, model, design):
    graph = nx.Graph()
    graph.add_nodes_from(range(len(regions)))
    graph.add_edges_from(polytope_adjacency(regions))
    components = list(nx.connected_components(graph))
    stats = dict(components=[sorted(c) for c in components],barriers=[],lines=0,attempts=0)
    pairs = []
    for a,b in combinations(components,2):
        barrier = first_link_barrier([regions[i] for i in a],[regions[i] for i in b],model)
        if barrier:
            stats["barriers"].append(barrier)
        else:
            pairs.extend(product(sorted(a),sorted(b)))
    if not pairs:
        stats["status"] = "first_link_barrier" if len(components)>1 else "already_connected"
        return None,stats
    lines = list(candidate_lines(regions,pairs,model))
    stats["lines"] = len(lines)
    if not lines:
        stats["status"] = "no_candidate_line"
        return None,stats
    # Diversify endpoint locations before expensive full-volume certification.
    rng = np.random.default_rng(SEED)
    rng.shuffle(lines)
    chosen, seen = [], set()
    for i,k,axis,x,y in lines:
        key = (axis,*np.floor((x+y)/.8).astype(int))
        if key in seen:
            continue
        seen.add(key)
        active = [j for j in range(3) if j != axis]
        stats["attempts"] += 1
        for widths in ((.13,.32),(.07,.16),(.04,.06),(.012,.012)):
            w = np.zeros(3)
            w[active] = widths
            lower,upper = np.maximum(x-w,-np.pi),np.minimum(y+w,np.pi)
            if not certified_box(lower,upper,model):
                continue
            p = ReliablePolytope(np.vstack([np.eye(3),-np.eye(3)]),np.r_[upper,-lower])
            if any(interior_point(np.vstack([p.A,regions[n].A]),np.r_[p.b,regions[n].b]) is None
                   for n in (i,k)):
                continue
            score = LockDesign(regions+[p],design).fractions(range(len(regions)+1))[1]
            info = dict(parents=[i,k],axis=axis+1,lower=lower.tolist(),upper=upper.tolist(),
                        design_connected=score,volume=float(np.prod(upper-lower)))
            chosen.append((p,info))
            break
        if len(chosen)>=20 or stats["attempts"]>=100:
            break
    stats["certified"] = len(chosen)
    if not chosen:
        stats["status"] = "no_certified_box"
        return None,stats
    p,info = max(chosen,key=lambda item:(item[1]["design_connected"],item[1]["volume"]))
    stats.update(status="bridged",selected=info)
    return p,stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source",type=Path)
    parser.add_argument("output",type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    for backend in ("np2","zo"):
        folder = args.output/backend
        folder.mkdir()
        for scene in PILOTS:
            path = args.source/backend/f"{scene}.npz"
            parents,meta = load_iris_checkpoint(path)
            design = json.loads((args.source/f"{scene}_design.json").read_text())
            baseline = LockDesign(parents,design)
            if (meta["model"] != load_iris_checkpoint(NP/path.name)[1]["model"]
                    or baseline.digest != meta["lock_design"]["sha256"]):
                raise ValueError("Source geometry or design mismatch")
            began = time.perf_counter()
            extra,report = bridge(parents,meta["model"],design)
            report.update(seed=SEED,source_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                          seconds=time.perf_counter()-began,original_parents=len(parents),
                          original_connected=baseline.fractions(range(len(parents)))[1])
            updated = parents if extra is None else parents+[extra]
            if extra is not None:
                meta["before_bridge"] = {k:meta.pop(k) for k in ("graph_checks","lock_design","parent_budget","selected")}
                goal,conn = LockDesign(updated,design).fractions(range(len(updated)))
                meta["lock_design"] = dict(sha256=baseline.digest,count=len(design),
                                            goal_fraction=goal,connected_fraction=conn)
            meta.update(bridge=report,faces=[len(r.b) for r in updated])
            save_iris_checkpoint(folder/path.name,updated,meta)
            saved,_ = load_iris_checkpoint(folder/path.name)
            assert len(saved)==len(updated) and all(np.array_equal(a.A,b.A) and np.array_equal(a.b,b.b)
                                                    for a,b in zip(parents,saved))
            write_json(folder/f"{scene}.json",report)
            write_json(args.output/f"{scene}_design.json",design)
            print(scene,backend,report,flush=True)


if __name__=="__main__":
    main()
