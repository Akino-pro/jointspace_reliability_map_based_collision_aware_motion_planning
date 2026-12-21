"""Join frozen weight screens to selected routes and measured recovery."""
from pathlib import Path
import csv,json
from statistics import mean
root=Path(__file__).parent
def load(f):
    with (root/f).open() as fp:
        return list(csv.DictReader(fp))
cohort=load("distinct.csv")
rows=[]
for r in cohort:
    g,i=r["group"],r["scene"]
    s=json.loads((root/f"{g}{i}.json").read_text())
    routes={x["method"]:x for x in load(f"route_{g}{i}.csv")}
    assert s["eligible"] and all(s["counts"].values())
    assert all(abs(float(x["length"])-float(r[m+"_rad"]))<1e-6 for m,x in routes.items())
    rows.append(dict(group=g,scene=i,nodes=s["nodes"],**s["counts"],
                    M3_difference_pct=round(float(routes["collision"]["fraction"])*100,4),
                    M4_difference_pct=round(float(routes["connected"]["fraction"])*100,4),
                    M3_success=int(r["collision"]),M4_success=int(r["connected"]),
                    M4_minus_M3=int(r["connected"])-int(r["collision"])))
with (root/"weight_effect.csv").open("w") as f:
    w=csv.DictWriter(f,fieldnames=rows[0],lineterminator="\n")
    w.writeheader()
    w.writerows(rows)
print("both zero",sum(r["M3_difference_pct"]==r["M4_difference_pct"]==0 for r in rows))
print("offline",[(k,mean(float(r[k]) for r in load("offline.csv"))) for k in ("seconds","setup_s")])
print("high length",mean(float(r["high"]) for r in load("length_check.csv")))
print("hits",sum(int(r["hits"]) for r in load("offline.csv")),sum(int(r["safe_goals"]) for r in load("offline.csv")))

# Descriptive only. Selection by observed trajectory would bias a primary comparison.
exposed=[r for r,z in zip(cohort,rows) if z["M3_difference_pct"]>0 or z["M4_difference_pct"]>0]
with (root/"exposed_descriptive.csv").open("w") as f:
    w=csv.DictWriter(f,fieldnames=list(exposed[0]),lineterminator="\n")
    w.writeheader()
    w.writerows(exposed)
for k in ("length","kinematic","collision","connected"):
    print(k,sum(int(r[k]) for r in exposed),mean(float(r[k+"_rad"]) for r in exposed))
