"""Matched 4R candidate ranking. Selection reads only geometry and nominal plans."""
import json
import sys
from pathlib import Path
from time import perf_counter
import numpy as np
from scripts.spatial4R_pilot import arm, geometry, inputs, digest, write_json, METHODS, FRACTIONS
from scripts.spatial4R_pilot_replay import certify, recover

PREVIOUS = Path("results/spatial4r/np_pilot_02")
GRIDS = {"original":np.asarray(FRACTIONS),"shifted":(np.arange(10)+.5)/10}


def read(p):
    return json.loads(p.read_text())


def interpolate(path,fractions):
    fractions = np.asarray(fractions,dtype=float)
    arc,ids = np.unique(np.r_[0.,np.cumsum(np.linalg.norm(np.diff(path,axis=0),axis=1))],return_index=True)
    if arc[-1]<=0:
        raise ValueError("Zero length path")
    return np.column_stack([np.interp(arc[-1]*fractions,arc,col) for col in path[ids].T])


def predict(q,parents,intervals):
    _,safe,reach = intervals
    inside = [np.all(q@p.A.T<=p.b+1e-8,axis=1) for p in parents]
    if not np.all(np.any(inside,axis=0)):
        raise ValueError("Sample outside IRIS cover")
    def hit(j,spans):
        out = np.zeros(len(q),bool)
        for a,b in spans:
            out |= (a-1e-8<=q[:,j]) & (q[:,j]<=b+1e-8)
        return out
    conn = np.column_stack([np.any([ok & hit(j,reach[j][i]) for i,ok in enumerate(inside)],axis=0)
                            for j in range(4)])
    return conn,np.column_stack([hit(j,safe[j]) for j in range(4)])


def choose(rows):
    result = {}
    for metric,sign in (("weighted_cost",1),("normalized_cost",1),("arc_connected",-1),("arc_safe",-1)):
        result[metric] = min(rows,key=lambda k:(sign*rows[k][metric],rows[k]["length"],METHODS.index(k)))
    return result


def directories(out,i):
    return (PREVIOUS if i<4 else out)/str(i),out/str(i)


def select(out,i):
    src,dst = directories(out,i)
    dst.mkdir(parents=True,exist_ok=True)
    cfg,path,ps,obs,start,goal = inputs(src)
    nom = read(src/"nominal.json")
    assert nom["cover_sha256"]==digest(path) and set(nom["methods"])==set(METHODS)
    stats,regions,edges,env,targets,intervals = geometry(src)
    assert all(stats[k]==nom["stats"][k] for k in ("geometry_sha256","target_sha256"))
    rows = {}
    for k in METHODS:
        m = nom["methods"][k]
        if not m["success"]:
            continue
        p = np.array(m["waypoints"])
        assert np.linalg.norm(p[0]-start)<1e-6 and np.linalg.norm(arm.position(p[-1])-goal)<1e-6
        assert certify(p,obs)
        t = perf_counter()
        ds = np.linalg.norm(np.diff(p,axis=0),axis=1)
        route = m["region_route"]
        assert len(ds)==len(route)
        cost = float(ds@np.array([1.01-regions[r].scores["connected"] for r in route]))
        if k=="connected":
            assert abs(cost-m["cost"])<1e-6
        q = interpolate(p,(np.arange(100)+.5)/100)
        c,s = predict(q,ps,intervals)
        rows[k] = dict(length=float(ds.sum()),weighted_cost=cost,normalized_cost=cost/float(ds.sum()),
                       arc_connected=int(c.sum()),arc_safe=int(s.sum()),score_s=perf_counter()-t)
    if not rows:
        raise ValueError("No valid candidate")
    record = dict(scene=i,nominal=digest(src/"nominal.json"),protocol=digest(out/"protocol.json"),
                  candidates=rows,chosen=choose(rows),setup_s=nom["stats"]["setup_s"],
                  generation_s=sum(m["query_s"] for m in nom["methods"].values()))
    write_json(dst/"selection.json",record)
    print(i,record["chosen"],flush=True)


def validate(t,q,j,goal,obs):
    assert t["failed_joint"]==j+1 and np.max(np.abs(np.array(t["failure_configuration"])-q))<1e-8
    if t["success"]:
        x = np.array(t["waypoints"])
        assert np.max(np.abs(x[:,j]-q[j]))<=1e-8 and np.linalg.norm(x[0]-q)<=1e-6
        assert np.linalg.norm(arm.position(x[-1])-goal)<=1e-6 and certify(x,obs)


def replay(out,i,legacy_direct=False):
    if read(out/"protocol.json").get("fallback")=="disabled" and legacy_direct:
        raise ValueError("Direct recovery is disabled by the frozen protocol")
    src,dst = directories(out,i)
    cfg,path,ps,obs,start,goal = inputs(src)
    selection = read(dst/"selection.json")
    assert selection["nominal"]==digest(src/"nominal.json")
    assert selection["protocol"]==digest(out/"protocol.json")
    nom = read(src/"nominal.json")
    stored = {}
    if i<4 and legacy_direct:
        previous = read(src/"online.json")
        assert previous["source"]==selection["nominal"]
        stored = {(r["method"],r["position"],r["joint"]):r["trial"] for r in previous["rows"]}
    for name,fractions in GRIDS.items():
        results = {}
        for k in selection["candidates"]:
            p = np.array(nom["methods"][k]["waypoints"])
            trials = []
            for f,q in zip(fractions,interpolate(p,fractions)):
                for j in range(4):
                    if stored and name=="original":
                        t = stored[k,f,j+1]
                    else:
                        t = recover(q,j,goal,path,obs,direct=legacy_direct)
                    validate(t,q,j,goal,obs)
                    trials.append(t)
            results[k] = trials
            print(i,name,k,sum(t["success"] for t in trials),flush=True)
        write_json(dst/(name+".json"),dict(selection=digest(dst/"selection.json"),
                   fractions=fractions.tolist(),direct_fallback=legacy_direct,trials=results))


if __name__=="__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("action",choices=("select","replay"))
    parser.add_argument("out",type=Path)
    parser.add_argument("index",type=int)
    parser.add_argument("--legacy-direct",action="store_true",help="Reproduce the historical direct fallback")
    args = parser.parse_args()
    if args.action=="select":
        select(args.out,args.index)
    else:
        replay(args.out,args.index,args.legacy_direct)
