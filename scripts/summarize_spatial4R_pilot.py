"""Keep the three related tasks and the additional diagnostic separate."""
import json
import sys
from collections import Counter
from pathlib import Path
import numpy as np
from scripts.spatial4R_pilot import METHODS, FRACTIONS, inputs, digest, write_json
from scripts.summarize_planar3R_holdout import table


def read(path):
    return json.loads(path.read_text())


def summarize(out,indices,label):
    offline,online,locks,tests = [],[],[],[]
    for i in indices:
        folder = out/str(i)
        cfg,path,ps,obs,start,goal = inputs(folder)
        nom = read(folder/"nominal.json")
        stats = nom["stats"]
        cov = read(folder/"coverage.json")
        assert nom["cover_sha256"]==digest(path)
        assert set(nom["methods"])==set(METHODS)
        assert all(not r["bad"] for r in cov.values())
        assert not cfg["checks"][-1]["collisions"] and not cfg["checks"][-1]["vertex_bad"]
        boundary = read(folder/"boundary.json")
        for mode in ("audit","online"):
            data = read(folder/(mode+".json"))
            assert data["source"]==digest(folder/("cover.json" if mode=="audit" else "nominal.json"))
            rows = data["rows"]
            expected = (48 if mode=="audit" else 40*sum(m["success"] for m in nom["methods"].values()))
            assert len(rows)==len({(r["method"],r["position"],r["joint"]) for r in rows})==expected
            checks = read(folder/(mode+"_256.json"))
            assert checks["source"]==digest(folder/(mode+".json"))
            assert {r["index"] for r in checks["rows"]}=={n for n,r in enumerate(rows)
                if not r["trial"]["success"] and r["trial"]["status"]!="unreachable"}
            tests.append(dict(scene=i,mode=mode,retested=len(checks["rows"]),
                additional=sum(r["trial"]["success"] for r in checks["rows"]),
                mismatches=boundary[mode]["old_mismatch"],
                corrected=sum(x["new"]==x["actual"] for x in boundary[mode]["changes"]),
                introduced=sum(x["new"]!=x["actual"] for x in boundary[mode]["changes"])))
            if mode=="audit":
                audit = rows
            else:
                locks.extend(rows)
        offline.append(dict(scene=i,iris_s=cfg["iris_seconds"],screen_s=sum(x["seconds"] for x in cfg["checks"]),
            **{k:stats[k] for k in ("nodes","edges","targets","trace_s","map_s","setup_s")},
            **{k+"_coverage":v["covered"]/v["free"] for k,v in cov.items()},
            trials=len(audit),successes=sum(r["trial"]["success"] for r in audit),
            **{k:sum(r[k]==r["trial"]["success"] for r in audit) for k in METHODS[1:]},
            same_m2_m3=nom["methods"]["kinematic"]["graph_task_sha256"]==nom["methods"]["collision"]["graph_task_sha256"]))
        direct = read(folder/"direct.json")
        assert direct["source"]==digest(folder/"online.json")
        assert {d["index"] for d in direct["checks"]}=={n for n,r in enumerate(rows)
            if r["trial"]["status"]=="no_path_in_iris_coverage"}
        for k,m in nom["methods"].items():
            assert m["hull_targets_sha256"]==stats["target_sha256"]
            ts = [r["trial"] for r in rows if r["method"]==k]
            assert len(ts)==40*int(m["success"])
            online.append(dict(scene=i,method=k,status=m["status"],length=m.get("length"),query_s=m["query_s"],
                               with_setup_s=stats["setup_s"]+m["query_s"],
                               direct_extra=sum(d["success"] for d in direct["checks"] if d["method"]==k),
                               trials=len(ts),success=sum(t["success"] for t in ts)))
    results = {}
    for k in METHODS:
        ms = [r for r in online if r["method"]==k]
        ts = [r["trial"] for r in locks if r["method"]==k]
        results[k] = dict(nominal=sum(m["status"]=="success" for m in ms),
            **{z:float(np.mean([r[z] for r in ms if r[z] is not None])) for z in ("length","query_s","with_setup_s")
               if any(r[z] is not None for r in ms)},
            direct_extra=sum(m["direct_extra"] for m in ms),
            trials=len(ts),statuses=dict(Counter(t["status"] for t in ts)),
            joints=[sum(t["success"] for t in ts if t["failed_joint"]==j) for j in range(1,5)],
            latency_ms=(np.percentile([1000*t["total_seconds"] for t in ts],[50,95]).tolist() if ts else []))
    for name,rows in (("offline",offline),("online",online),("checks",tests)):
        table(out/(label+"_"+name+".csv"),rows)
    write_json(out/(label+"_summary.json"),results)


if __name__=="__main__":
    root = Path(sys.argv[1])
    summarize(root,range(3),"pilot")
    summarize(root,[3],"diagnostic")
