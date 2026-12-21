"""Validate and summarize 4R expansion, matched replay and replanning separately."""
from pathlib import Path
import sys
import json
from collections import Counter
import numpy as np
from scripts.spatial4R_expand import BASE
from scripts.spatial4R_pilot import inputs, digest, write_json, METHODS, FRACTIONS, arm
from scripts.spatial4R_pilot_replay import certify, paths
from scripts.summarize_planar3R_holdout import table


def read(path):
    return json.loads(path.read_text())


def key(r):
    return r["method"],r["position"],r["joint"]


def validate(rows,nom,obs,goal):
    actual = {key(r):r for r in rows}
    expected = {(m,f,j):q for m,f,q in paths(nom,obs) for j in range(1,5)}
    assert len(actual)==len(rows) and actual.keys()==expected.keys()
    for k,r in actual.items():
        t = r["trial"]
        q = expected[k]
        j = r["joint"]-1
        assert t["failed_joint"]==j+1 and np.allclose(q,t["failure_configuration"],rtol=0,atol=1e-9)
        if t["success"]:
            x = np.array(t["waypoints"])
            assert np.max(np.abs(x[:,j]-q[j]))<=1e-8 and np.linalg.norm(x[0]-q)<=1e-6
            assert np.linalg.norm(arm.position(x[-1])-goal)<=1e-6 and certify(x,obs)
    return actual


def summarize(out,indices,label):
    offline,online,paired = [],[],[]
    samples = {m:[] for m in METHODS}
    for i in indices:
        src,folder = BASE/str(i),out/str(i)
        cfg,path,ps,obs,start,goal = inputs(folder)
        assert cfg["source_sha256"]==inputs(src)[0]["sha256"]
        old,new = [read(p/"nominal.json") for p in (src,folder)]
        assert old["cover_sha256"]==cfg["source_sha256"] and new["cover_sha256"]==digest(path)
        assert set(new["methods"])==set(METHODS)
        stats = new["stats"]
        aud = read(folder/"audit.json")
        assert aud["source"]==digest(folder/"cover.json") and len(aud["rows"])==48
        audit = aud["rows"]
        cov = read(folder/"coverage.json")
        assert not any(v["bad"] for v in cov.values())
        assert all(not e["collisions"] and not e["vertex_bad"] for e in cfg["growth"] if e["accepted"])
        offline.append(dict(scene=i,parents=cfg["regions"],goal_samples=cfg["goal_samples"],
            before=cfg["initial_hits"],after=cfg["final_hits"],expansion_s=cfg["expansion_s"],
            full_cover_s=cfg["iris_seconds"]+sum(r["seconds"] for r in cfg["checks"])+cfg["expansion_s"],
            **{k:stats[k] for k in ("nodes","edges","targets","trace_s","map_s","setup_s")},
            **{k+"_coverage":v["covered"]/v["free"] for k,v in cov.items()},
            audit_n=len(audit),**{k:sum(r[k]==r["trial"]["success"] for r in audit) for k in METHODS[1:]}))
        before = read(src/"online.json")
        extra = read(src/"direct.json")
        assert before["source"]==digest(src/"nominal.json") and extra["source"]==digest(src/"online.json")
        rescued = {key(before["rows"][d["index"]]) for d in extra["checks"] if d["success"]}
        previous = validate(before["rows"],old,obs,goal)
        fixed = read(folder/"fixed.json")
        assert fixed["source"]==digest(folder/"cover.json")+digest(src/"nominal.json")
        saved = validate(fixed["rows"],old,obs,goal)
        for k,r in previous.items():
            t,u = r["trial"],saved[k]["trial"]
            paired.append(dict(scene=i,method=k[0],fraction=k[1],joint=k[2],
                old_slice=t["success"],new_slice=u["slice_success"],
                old_total=t["success"] or k in rescued,new_total=u["success"],
                old_pred=r["connected"],new_pred=saved[k]["connected"]))
        data = read(folder/"online.json")
        assert data["source"]==digest(folder/"nominal.json")
        validate(data["rows"],new,obs,goal)
        for name,m in new["methods"].items():
            assert m["hull_targets_sha256"]==stats["target_sha256"]
            rs = [r for r in data["rows"] if r["method"]==name]
            ts = [r["trial"] for r in rs]
            samples[name].extend(ts)
            online.append(dict(scene=i,method=name,status=m["status"],length=m.get("length"),query_s=m["query_s"],
                with_setup_s=m["query_s"]+stats["setup_s"],trials=len(ts),
                slice=sum(t["slice_success"] for t in ts),direct=sum(t["status"]=="direct_success" for t in ts),
                total=sum(t["success"] for t in ts),mismatch=sum(r["connected"]!=r["trial"]["slice_success"] for r in rs)))
    report = {}
    for name,ts in samples.items():
        ms = [r for r in online if r["method"]==name]
        report[name] = dict(nominal=sum(r["status"]=="success" for r in ms),
            **{k:float(np.mean([m[k] for m in ms if m[k] is not None])) for k in ("query_s","with_setup_s","length")
               if any(m[k] is not None for m in ms)},
            trials=len(ts),success=sum(t["success"] for t in ts),statuses=dict(Counter(t["status"] for t in ts)),
            joints=[sum(t["success"] for t in ts if t["failed_joint"]==j) for j in range(1,5)],
            median_p95_ms=np.percentile([1000*t["total_seconds"] for t in ts],[50,95]).tolist() if ts else [])
    for mode in ("slice","total"):
        d = [(int(r["old_"+mode]),int(r["new_"+mode])) for r in paired]
        report["fixed_"+mode] = dict(before=sum(x for x,y in d),after=sum(y for x,y in d),
                                     gained=d.count((0,1)),lost=d.count((1,0)))
    for name,rows in (("offline",offline),("online",online),("fixed",paired)):
        table(out/(label+"_"+name+".csv"),rows)
    write_json(out/(label+"_summary.json"),report)


if __name__=="__main__":
    root = Path(sys.argv[1])
    summarize(root,range(3),"pilot")
    summarize(root,[3],"diagnostic")
