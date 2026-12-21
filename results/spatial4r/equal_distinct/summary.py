"""Matched IRIS-only comparison of unchanged M1-M4 on the equal-link 4R."""
from collections import Counter
from pathlib import Path
import sys
import numpy as np
from scripts.spatial4R_equal import arm, inputs, read, digest, write_json, METHODS
from scripts.summarize_spatial4R_expand import validate
from scripts.summarize_planar3R_holdout import table


def paired(rows):
    scores = np.array([[r[k] for k in METHODS] for r in rows])
    lengths = np.array([[r[k+"_rad"] for k in METHODS] for r in rows])
    trials = sum(r["trials_per_method"] for r in rows)
    ratios = 100*(lengths[:,-1]/lengths[:,0]-1)
    result = dict(tasks=len(rows),trials_per_method=trials,
        mean_length_rad=dict(zip(METHODS,lengths.mean(axis=0).tolist())),
        successes=dict(zip(METHODS,scores.sum(axis=0).tolist())),
        mean_length_increase_pct=float(100*(lengths[:,-1].mean()/lengths[:,0].mean()-1)),
        task_length_increase_pct=dict(zip(["median","p90","max"],np.percentile(ratios,[50,90,100]).tolist())))
    for j,k in enumerate(METHODS[:-1]):
        d = scores[:,-1]-scores[:,j]
        result["vs_"+k] = dict(delta_pp=float(d.sum()*100/trials),wins=int((d>0).sum()),
                              ties=int((d==0).sum()),losses=int((d<0).sum()))
    return result


def summarize(out):
    arm.select_robot("equal")
    protocol = read(out/"protocol.json")
    assert protocol["dh"]==arm.PARAMETERS and protocol["lock_probabilities"]==[.25]*4
    offline,online,tasks,checks = [],[],[],[]
    trials = {k:[] for k in METHODS}
    for spec in protocol["tasks"]:
        screen=out/("new%d.json"%spec["index"])
        if not screen.exists() or not read(screen)["eligible"]: continue
        i = spec["index"]
        f = out/"expanded"/str(i)
        cfg,path,ps,obs,start,goal = inputs(f)
        assert read(screen)["cover"]==digest(path)
        assert cfg["robot"]=="equal" and cfg["obstacles"]==spec["obstacles"] and cfg["seeds"]==spec["seeds"]
        assert cfg["source_sha256"]==inputs(out/str(i))[0]["sha256"]
        cov = read(f/"coverage.json")
        assert not any(r["bad"] for r in cov.values())
        assert not cfg["checks"][-1]["collisions"] and not cfg["checks"][-1]["vertex_bad"]
        assert all(not e["collisions"] and not e["vertex_bad"] for e in cfg["growth"] if e["accepted"])
        a = read(f/"audit.json")
        n = read(f/"nominal.json")
        o = read(f/"online.json")
        assert a["source"]==digest(f/"cover.json") and len(a["rows"])==48
        assert o["source"]==digest(f/"nominal.json") and n["cover_sha256"]==digest(path)
        assert n["failure_probabilities"]==[.25]*4 and n["epsilon"]==.01 and set(n["methods"])==set(METHODS)
        for d in (a,o):
            assert not d["direct_fallback"]
            assert all("direct_s" not in r["trial"] and r["trial"]["success"]==r["trial"]["slice_success"] for r in d["rows"])
        validate(o["rows"],n,obs,goal)
        assert n["protocol"]==digest(out/"protocol.json")
        runs={p:read(f/(p+".json")) for p in protocol["pairs"]}
        for p,r in runs.items():
            assert n["sources"][p]==digest(f/(p+".json"))
            assert r["cover_sha256"]==digest(path)
        high=read(f/"high.json")
        h=high["methods"]["length"]
        hr=read(f/"high_locks.json")
        assert high["cover_sha256"]==digest(path) and hr["source"]==digest(f/"high.json") and len(hr["rows"])==40
        assert all(high["stats"][k]==n["stats"][k] for k in ("geometry_sha256","target_sha256"))
        checks.append(dict(scene=i,matched=n["methods"]["length"]["length"],high=h["length"],high_s=h["query_s"],
            high_success=sum(t["success"] for t in hr["rows"]),stage2_status=h["quality"]["status"],stage2_gap=h["quality"]["relative_gap"]))
        stats = n["stats"]
        offline.append(dict(scene=i,parents=len(ps),hits=cfg["final_hits"],safe_goals=cfg["goal_samples"],
            seconds=cfg["iris_seconds"]+sum(r["seconds"] for r in cfg["checks"])+cfg["expansion_s"]+cfg["additional_s"],
            **{k:stats[k] for k in ("nodes","edges","targets","setup_s","map_s","trace_s")},
            **{k+"_coverage":r["covered"]/r["free"] for k,r in cov.items()},
            audit_n=len(a["rows"]),**{k:sum(r[k]==r["trial"]["success"] for r in a["rows"]) for k in METHODS[1:]},
            m2_m3_equal=n["methods"]["kinematic"]["graph_task_sha256"]==n["methods"]["collision"]["graph_task_sha256"]))
        row = dict(scene=i,trials_per_method=40)
        for k,m in n["methods"].items():
            valid=[p for p,r in runs.items() if r["methods"][k]["success"]]
            winner=min(valid,key=lambda p:runs[p]["methods"][k]["cost"])
            assert n["selection"][k]==winner and m==runs[winner]["methods"][k]
            total=sum(r["methods"][k]["query_s"] for r in runs.values())
            assert m["hull_targets_sha256"]==stats["target_sha256"]
            ts = [r["trial"] for r in o["rows"] if r["method"]==k]
            assert len(ts)==40*int(m["success"])
            if m["success"]:
                assert Counter(t["failed_joint"] for t in ts)=={j:10 for j in range(1,5)}
                row[k] = sum(t["success"] for t in ts)
                row[k+"_rad"] = m["length"]
            trials[k].extend(ts)
            online.append(dict(scene=i,method=k,status=m["status"],query_s=total,valid_seeds=len(valid),
                with_setup_s=stats["setup_s"]+total,length=m.get("length"),
                count=len(ts),slice=sum(t["success"] for t in ts)))
        if all(m["success"] for m in n["methods"].values()):
            row["extra_pct"] = 100*(row["connected_rad"]/row["length_rad"]-1)
            tasks.append(row)
    for name,rows in (("offline",offline),("online",online),("paired",tasks)):
        table(out/(name+".csv"),rows)
    table(out/"length_check.csv",checks)
    result = dict(scheduled=len(protocol["tasks"]),matched=paired(tasks) if tasks else None,methods={})
    for k,ts in trials.items():
        rs = [r for r in online if r["method"]==k]
        result["methods"][k] = dict(nominal=sum(r["status"]=="success" for r in rs),
            **{key:float(np.mean([r[key] for r in rs])) for key in ("query_s","with_setup_s")},
            statuses=dict(Counter(t["status"] for t in ts)),
            joints=[sum(t["success"] for t in ts if t["failed_joint"]==j) for j in range(1,5)],
            median_p95_ms=np.percentile([1000*t["total_seconds"] for t in ts],[50,95]).tolist() if ts else [])
    import csv
    from itertools import chain
    groups={"new":tasks,"dev":[],"old":[]}
    selection=[]
    for g,count in (("dev",4),("old",6),("new",len(protocol["tasks"]))):
        for i in range(count):
            report=out/f"{g}{i}.json"
            if g=="new" and not report.exists(): continue
            r=read(report)
            selection.append(dict(group=g,scene=i,nodes=r["nodes"],eligible=r["eligible"],**r["counts"]))
            if not r["eligible"] or g=="new": continue
            if g=="dev":
                with (out.parent/"equal_multistart"/f"rows{i}.csv").open() as fp:
                    chosen=[x for x in csv.DictReader(fp) if x["selected"]=="1"]
                assert len(chosen)==4
                row=dict(scene=i,trials_per_method=40)
                for x in chosen:
                    row[x["method"]]=int(x["success"])
                    row[x["method"]+"_rad"]=float(x["length"])
                folder=out.parent/"equal_factor"/"replanned"/str(i)
            else:
                folder=out.parent/"equal_holdout"/"expanded"/str(i)
                with (out.parent/"equal_holdout"/"paired.csv").open() as fp:
                    raw=next(x for x in csv.DictReader(fp) if int(x["scene"])==i)
                row=dict(scene=i,trials_per_method=40)
                for k in METHODS:
                    row[k]=int(raw[k])
                    row[k+"_rad"]=float(raw[k+"_rad"])
            assert r["cover"]==digest(folder/"expanded.npz")
            assert r["graph"]==read(folder/"nominal.json")["stats"]["geometry_sha256"]
            row["extra_pct"]=100*(row["connected_rad"]/row["length_rad"]-1)
            groups[g].append(row)
    table(out/"screening.csv",selection)
    cohort=[dict(group=g,**r) for g in ("dev","old","new") for r in groups[g]]
    assert len(cohort)==10 and len(tasks)==5
    table(out/"distinct.csv",cohort)
    result["eligible_ten"]=paired(cohort)
    result["without_repaired_task"]=paired([r for r in cohort if not (r["group"]=="new" and r["scene"]==3)])
    result["scheduled"]=len(tasks)
    write_json(out/"summary.json",result)
    print(result["matched"],result["eligible_ten"])

if __name__=="__main__":
    summarize(Path(sys.argv[1]))
