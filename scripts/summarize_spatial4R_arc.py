"""Compare offline predictions, online validation and full candidate costs."""
import sys
from pathlib import Path
import numpy as np
from scripts.spatial4R_arc import (METHODS, GRIDS, choose, read, inputs, directories,
    digest, write_json, interpolate, validate)
from scripts.summarize_planar3R_holdout import table


def summarize(out,indices,label):
    candidates,choices,offline = [],[],[]
    iris_only = read(out/"protocol.json").get("fallback")=="disabled"
    for i in indices:
        src,dst = directories(out,i)
        cfg,path,ps,obs,start,goal = inputs(src)
        nom = read(src/"nominal.json")
        sel = read(dst/"selection.json")
        assert sel["protocol"]==digest(out/"protocol.json") and sel["nominal"]==digest(src/"nominal.json")
        assert sel["chosen"]==choose(sel["candidates"]) and nom["cover_sha256"]==digest(path)
        assert set(sel["candidates"])==set(METHODS)
        assert not any(row["bad"] for row in read(src/"coverage.json").values())
        offline.append(dict(scene=i,parents=len(ps),covered=cfg["final_hits"],goal_samples=cfg["goal_samples"],
             base_s=cfg["iris_seconds"]+sum(x["seconds"] for x in cfg["checks"]),expansion_s=cfg["expansion_s"],
             graph_nodes=nom["stats"]["nodes"],edges=nom["stats"]["edges"],
             m2_m3_equal=nom["methods"]["kinematic"]["graph_task_sha256"]==nom["methods"]["collision"]["graph_task_sha256"]))
        for grid,fractions in GRIDS.items():
            data = read(dst/(grid+".json"))
            assert data["selection"]==digest(dst/"selection.json") and data["fractions"]==fractions.tolist()
            if iris_only and data.get("direct_fallback") is not False:
                raise ValueError("Expected slice-only replay")
            group = {}
            for k,v in sel["candidates"].items():
                m = nom["methods"][k]
                assert m["hull_targets_sha256"]==nom["stats"]["target_sha256"]
                ts = data["trials"][k]
                assert len(ts)==40
                samples = interpolate(np.array(m["waypoints"]),fractions)
                for n,t in enumerate(ts):
                    validate(t,samples[n//4],n%4,goal,obs)
                    if iris_only and ("direct_s" in t or t["success"]!=t["slice_success"] or t["status"]!=t["slice_status"]):
                        raise ValueError("Outside-cover fallback in IRIS-only replay")
                group[k] = dict(scene=i,grid=grid,candidate=k,**v,query_s=m["query_s"],
                     total=sum(t["success"] for t in ts),slice=sum(t["slice_success"] for t in ts),
                     direct=sum(t["status"]=="direct_success" for t in ts))
                candidates.append(group[k])
            extra = sum(r["score_s"] for r in group.values())
            for rule,k in {**{x:x for x in METHODS},**sel["chosen"]}.items():
                r = group[k]
                time = r["query_s"] if rule in METHODS else sel["generation_s"]+extra
                choices.append(dict(scene=i,grid=grid,rule=rule,candidate=k,query_s=time,setup_s=sel["setup_s"],
                   with_setup_s=time+sel["setup_s"],**{z:r[z] for z in ("length","total","slice","direct")},
                   vs_m4=r["total"]-group["connected"]["total"],
                   best_slice=max(v["slice"] for v in group.values()),
                   slice_regret=max(v["slice"] for v in group.values())-r["slice"]))
    result = {}
    for grid in GRIDS:
        result[grid] = {}
        for rule in dict.fromkeys(c["rule"] for c in choices):
            rs = [c for c in choices if c["rule"]==rule and c["grid"]==grid]
            result[grid][rule] = dict(trials=len(rs)*40,choices=[c["candidate"] for c in rs],
                  **{k:sum(c[k] for c in rs) for k in ("slice","direct","total","vs_m4","best_slice","slice_regret")},
                  **{k:float(np.mean([c[k] for c in rs])) for k in ("query_s","with_setup_s","length")})
    for name,rows in (("offline",offline),("candidates",candidates),("choices",choices)):
        table(out/(label+"_"+name+".csv"),rows)
    write_json(out/(label+"_summary.json"),result)


if __name__=="__main__":
    out = Path(sys.argv[1])
    summarize(out,range(4),"previous")
    if len(sys.argv)==2:
        summarize(out,range(4,8),"new")
