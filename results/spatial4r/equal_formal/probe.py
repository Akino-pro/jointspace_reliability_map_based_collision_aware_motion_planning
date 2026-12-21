"""Geometric screen. No nominal trajectories or recovery outcomes are read."""
import sys
from pathlib import Path
from itertools import combinations
import numpy as np
import networkx as nx
from pydrake.common import RandomGenerator
from pydrake.geometry.optimization import HPolyhedron
from scripts.spatial4R_pilot import arm,inputs,task_branches,masks,overlaps,geometry,write_json,digest
from scripts.spatial4R_arc import read,interpolate,predict

root=Path(__file__).parent
arm.select_robot("equal")
group,index=sys.argv[1:]
cfg=read(root/"criteria.json")
i=int(index)
folder={"dev":root.parent/"equal_factor"/"replanned","old":root.parent/"equal_holdout"/"expanded",
        "new":root.parent/"equal_distinct"/"expanded","reserve":root/"expanded"}[group]/index
info,path,ps,obs,start,goal=inputs(folder)
assert not any(x["bad"] for x in read(folder/"coverage.json").values())
branches,_=task_branches(info,ps,goal)
intervals=masks(ps,branches,obs)
graph=nx.Graph()
graph.add_nodes_from(range(len(ps)))
cross={}
for a,b,*_ in overlaps(ps):
    region=HPolyhedron(np.vstack((ps[a].A,ps[b].A)),np.r_[ps[a].b,ps[b].b])
    center=region.ChebyshevCenter()
    graph.add_edge(a,b)
    cross[a,b]=cross[b,a]=(region,center)
sources=[a for a,p in enumerate(ps) if p.contains(start)]
goals=[]
for branch in branches:
    for q in branch[:-1]:
        if not arm.collision_free(q,obs): continue
        chains=[chain for a in sources for b,p in enumerate(ps) if p.contains(q) and nx.has_path(graph,a,b)
                for chain in nx.all_shortest_paths(graph,a,b)]
        if chains:
            goals.append((q,chains))
report=dict(group=group,index=i,cover=digest(path),criteria=digest(root/"criteria.json"),goals=len(goals),
            eligible=False,replicates=[])
def record():
    write_json(root/f"{group}{index}.json",report)
    print("PROBE",report,flush=True)
if not goals:
    report["reason"]="no reachable goal samples"
    record()
    sys.exit()
for rep in range(cfg["replicates"]):
    seed=cfg["seed"]+1000*["dev","old","new","reserve"].index(group)+i*10+rep
    rng=np.random.default_rng(seed)
    gen=RandomGenerator(seed)
    samples=[]
    for j in range(cfg["routes_per_replicate"]):
        q,chains=goals[rng.integers(len(goals))]
        chain=chains[rng.integers(len(chains))]
        points=[start]
        for a,b in zip(chain,chain[1:]):
            poly,center=cross[a,b]
            points.append(poly.UniformSample(gen,center,mixing_steps=40))
        points.append(q)
        for a,x,y in zip(chain,points,points[1:]):
            assert ps[a].contains(x,tol=1e-7) and ps[a].contains(y,tol=1e-7)
        n=cfg["samples_per_route"]
        samples.append(interpolate(np.array(points),(np.arange(n)+.5)/n))
    inside,safe=predict(np.vstack(samples),ps,intervals)
    rates=(inside.sum(axis=1)!=safe.sum(axis=1)).reshape(len(samples),-1).mean(axis=1)
    frac=float(np.mean(rates>=cfg["nonzero_route_fraction"]))
    report["replicates"].append(dict(seed=seed,mean=float(rates.mean()),fraction=frac))
report["local"]=all(r["mean"]>=cfg["min_mean_fraction_each"] and r["fraction"]>=cfg["minimum_route_fraction_each"] for r in report["replicates"])
if group=="reserve":
    try:
        stats,regions,edges,*_=geometry(folder)
    except ValueError as ex:
        if not any(k in str(ex) for k in ("node limit","edge budget","box limit","No valid sampled target")): raise
        report["reason"]=str(ex)
        record()
        sys.exit()
    counts={a+"_"+b:sum(abs(r.scores[a]-r.scores[b])>cfg["pairwise_tolerance"] for r in regions)
            for a,b in combinations(("kinematic","collision","connected"),2)}
    report.update(nodes=len(regions),edges=len(edges),counts={k:int(v) for k,v in counts.items()},
                  graph=stats["geometry_sha256"],targets=stats["target_sha256"])
    report["eligible"]=bool(report["local"] and all(counts.values()) and len(regions)<=cfg["max_nodes"] and len(edges)<=cfg["max_edges"])
else:
    pre=read(root.parent/"equal_distinct"/f"{group}{i}.json")
    assert pre["eligible"] and pre["cover"]==digest(path)
    report.update(nodes=pre["nodes"],eligible=None)
record()
