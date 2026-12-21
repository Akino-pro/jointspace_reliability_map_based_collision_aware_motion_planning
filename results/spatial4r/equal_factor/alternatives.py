"""Compare feasible pipeline outputs with M4's native cost, before reading lock outcomes."""
from pathlib import Path
import csv
root=Path(__file__).parent
rows=[]
for graph,prefix in [("original",""),("expanded","expanded_")]:
    for i in range(4):
        with (root/f"{prefix}scores{i}.csv").open() as f:
            pool=list(csv.DictReader(f))
        assert len(pool)==8
        for b in ("low","high"):
            same=[r for r in pool if r["budget"]==b]
            chosen=next(r for r in same if r["method"]=="connected")
            best=min(same,key=lambda r:float(r["m4_cost"]))
            diff=float(chosen["m4_cost"])-float(best["m4_cost"])
            rows.append(dict(graph=graph,scene=i,budget=b,m4_cost=chosen["m4_cost"],best=best["method"],
                             cheaper_by=diff,m4_success=chosen["success"],other_success=best["success"],
                             m4_length=chosen["length"],other_length=best["length"]))
            if diff>1e-6:
                print(graph,i,b,best["method"],round(diff,6),chosen["success"],best["success"])
with (root/"alternatives.csv").open("w") as f:
    w=csv.DictWriter(f,fieldnames=rows[0].keys(),lineterminator="\n")
    w.writeheader()
    w.writerows(rows)
