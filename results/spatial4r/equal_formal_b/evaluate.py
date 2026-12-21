from pathlib import Path
from scripts.spatial4R_pilot import arm,write_json,METHODS,digest,inputs
from scripts.spatial4R_arc import read
from scripts.spatial4R_pilot_replay import replay
from scripts.summarize_planar3R_holdout import table
from scripts.summarize_spatial4R_expand import validate
root=Path(__file__).parent
arm.select_robot("equal")
import sys, statistics
i=sys.argv[1]
assert int(i) in read(root/"decision.json")["eligible"]
f=root/"expanded"/i
cfg,path,_,obs,start,goal=inputs(f)
screen=read(root/f"reserve{i}.json")
chosen={}
sources={}
pairs=read(root/"criteria.json")["rounding_pairs"]
totals={}
valid={}
for name in METHODS:
    opts={}
    totals[name]=0
    for pair in pairs:
        p=f/(name+pair+".json")
        d=read(p)
        assert d["cover_sha256"]==screen["cover"]==digest(path) and d["stats"]["geometry_sha256"]==screen["graph"]
        assert d["stats"]["target_sha256"]==screen["targets"] and d["epsilon"]==.01 and d["failure_probabilities"]==[.25]*4
        m=d["methods"][name]
        totals[name]+=m["query_s"]
        if m["success"]: opts[pair]=m
        sources[p.name]=digest(p)
    valid[name]=len(opts)
    if not opts:
        chosen[name]=("",m)
        continue
    chosen[name]=min(opts.items(),key=lambda item:item[1]["cost"])
nom=dict(d,methods={n:r[1] for n,r in chosen.items()},sources=sources,selection={n:r[0] for n,r in chosen.items()})
write_json(f/"nominal.json",nom)
if any(valid.values()): replay(f,"online")
else: write_json(f/"online.json",dict(rows=[],source=digest(f/"nominal.json"),direct_fallback=False))
online=read(f/"online.json")
assert online["source"]==digest(f/"nominal.json") and not online["direct_fallback"]
validate(online["rows"],nom,obs,goal)
results=[]
for name,(pair,m) in chosen.items():
    trials=[r["trial"] for r in online["rows"] if r["method"]==name]
    assert len(trials)==(40 if valid[name] else 0)
    results.append(dict(scene=i,method=name,pair=pair,valid_seeds=valid[name],planned=m["success"],
                        length=m.get("length"),locks=len(trials),success=sum(t["success"] for t in trials),
                        query_s=totals[name],recovery_median_s=statistics.median(t["total_seconds"] for t in trials) if trials else None))
table(root/f"offline{i}.csv",[dict(scene=i,hits=cfg["final_hits"],safe_goals=cfg["goal_samples"],
    build_s=cfg["iris_seconds"]+sum(r["seconds"] for r in cfg["checks"])+cfg["expansion_s"]+cfg["additional_s"],
    setup_s=d["stats"]["setup_s"],nodes=screen["nodes"],edges=screen["edges"])])
table(root/f"result{i}.csv",results)
