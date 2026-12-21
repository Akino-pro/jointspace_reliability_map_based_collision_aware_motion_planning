from pathlib import Path
from statistics import mean
import csv,json
root=Path(__file__).parent
methods=["length","kinematic","collision","connected"]
pairs=("00","01","10","11")
rows={}
for i in range(4):
    with (root/f"rows{i}.csv").open() as f:
        for row in csv.DictReader(f):
            rows[i,row["method"],row["run"]]=row
assert len(rows)==96
summary=[]
for run in (*pairs,"best","wide","large"):
    peers=[]
    for m in methods:
        chosen=[]
        times=[]
        for i in range(4):
            pool=[rows[i,m,p] for p in pairs]
            best=min(pool,key=lambda x:float(x["cost"]))
            assert best["selected"]=="1"
            x=best if run=="best" else rows[i,m,run]
            chosen.append(x)
            times.append(sum(float(y["query_s"]) for y in pool) if run=="best" else float(x["query_s"]))
        hits=[int(x["success"]) for x in chosen]
        summary.append(dict(run=run,method=m,counts="/".join(map(str,hits)),success=sum(hits),
            length=mean(float(x["length"]) for x in chosen),query_s=mean(times),
            mean_cost=mean(float(x["cost"]) for x in chosen)))
        peers.append(chosen)
    misses=[i for i in range(4) if float(peers[-1][i]["cost"])>min(float(r[i]["m4_cost"]) for r in peers)+1e-6]
    print(run, "M4 missed peer on",misses)
with (root/"summary.csv").open("w") as f:
    w=csv.DictWriter(f,fieldnames=list(summary[0]),lineterminator="\n")
    w.writeheader()
    w.writerows(summary)
for i in range(4):
    print("M4",i,[(p,round(float(rows[i,"connected",p]["cost"]),5),rows[i,"connected",p]["success"]) for p in pairs])
