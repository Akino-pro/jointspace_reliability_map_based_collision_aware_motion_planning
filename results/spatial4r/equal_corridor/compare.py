"""Descriptive check after freezing all geometric probes and the pilot ID."""
from pathlib import Path
import csv
from scripts.summarize_planar3R_holdout import table
root=Path(__file__).parent
def load(p):
    with p.open() as f:
        return list(csv.DictReader(f))
old=load(root.parent/"equal_distinct"/"weight_effect.csv")
probes=load(root/"probes.csv")
rows=[]
for s in old:
    r=next(a for a in probes if (a["group"],a["index"])==(s["group"],s["scene"]))
    observed=max(float(s[k]) for k in ("M3_difference_pct","M4_difference_pct"))>0
    rows.append(dict(group=s["group"],scene=s["scene"],predicted=r["local"]=="True",observed=observed,
                     sample1=r["mean1"],sample2=r["mean2"],M3_pct=s["M3_difference_pct"],M4_pct=s["M4_difference_pct"]))
table(root/"historical_check.csv",rows)
print(sum(r["predicted"]==r["observed"] for r in rows),len(rows))
