"""Paired epsilon sensitivity, with a separate common-candidate diagnostic."""
import csv,json
from pathlib import Path
from statistics import mean
root=Path(__file__).parent
prior=root.parent/"equal_multistart"
eps=("01","05","10","20")
pairs=("00","01","10","11")
def read(f):
    return json.loads(f.read_text())
def hits(records):
    assert len(records)==40
    return sum(t["success"] for t in records)
def save(f,rs):
    with (root/f).open("w") as file:
        w=csv.DictWriter(file,fieldnames=list(rs[0]),lineterminator="\n")
        w.writeheader()
        w.writerows(rs)
rows=[]
pool=[]
for i in range(4):
    old=read(root/f"shift{i}.json")
    with (prior/f"rows{i}.csv").open() as f:
        history=[r for r in csv.DictReader(f) if r["run"] in pairs]
    candidates={}
    for method in ("length","kinematic","collision","connected"):
        group=[r for r in history if r["method"]==method]
        x=min(group,key=lambda r:float(r["cost"]))
        assert x["selected"]=="1" and len(group)==4
        rows.append(dict(scene=i,method=method,epsilon="-" if method=="length" else 0.01,pair=x["run"],
                         original=int(x["success"]),shifted=hits(old[method]["shifted"]),length=float(x["length"]),
                         cost=float(x["cost"]),query_s=sum(float(r["query_s"]) for r in group),setup_s=float(x["setup_s"])))
        if method=="connected":
            for r in group:
                candidates["01",r["run"]]=float(r["cost"]),float(r["length"]),int(r["success"])
    for e in eps[1:]:
        folder=root/e/str(i)
        s=read(folder/"selection.json")
        locks=read(folder/"locks.json")
        times=[]
        for p in pairs:
            data=read(folder/(p+".json"))
            m=data["methods"]["connected"]
            assert locks[p]["source"]==s["hashes"][p] and s["costs"][p]==m["cost"]
            for j,k in enumerate(("solver_settings","stage2_solver_settings")):
                a=m[k]
                assert (a["rounding_seed"],a["max_rounded_paths"],a["max_rounding_trials"])==(int(p[j]),100,150)
            candidates[e,p]=m["cost"],m["length"],hits(locks[p]["original"])
            times.append(m["query_s"])
        p=s["best"]
        c,l,h=candidates[e,p]
        assert c==min(candidates[e,k][0] for k in pairs)
        rows.append(dict(scene=i,method="connected",epsilon=int(e)/100,pair=p,original=h,
                        shifted=hits(locks[p]["shifted"]),length=l,cost=c,query_s=sum(times),setup_s=data["stats"]["setup_s"]))
    for e in eps:
        def cost(k):
            c,l,h=candidates[k]
            return c+(int(e)-int(k[0]))/100*l
        k=min(candidates,key=cost)
        native=min(cost((e,p)) for p in pairs)
        pool.append(dict(scene=i,epsilon=int(e)/100,source_epsilon=int(k[0])/100,pair=k[1],
                         cheaper_by=native-cost(k),length=candidates[k][1],original=candidates[k][2]))
save("paired.csv",rows)
save("pool.csv",pool)
summary=[]
for key in dict.fromkeys((r["method"],r["epsilon"]) for r in rows):
    group=[r for r in rows if (r["method"],r["epsilon"])==key]
    assert len(group)==4
    summary.append(dict(method=key[0],epsilon=key[1],counts="/".join(str(r["original"]) for r in group),
        original=sum(r["original"] for r in group),shifted=sum(r["shifted"] for r in group),
        length=mean(r["length"] for r in group),query_s=mean(r["query_s"] for r in group),setup_s=mean(r["setup_s"] for r in group)))
save("summary.csv",summary)
for e in eps:
    g=[r for r in pool if r["epsilon"]==int(e)/100]
    print("common",e,sum(r["cheaper_by"]>1e-6 for r in g),sum(r["original"] for r in g),mean(r["length"] for r in g))
