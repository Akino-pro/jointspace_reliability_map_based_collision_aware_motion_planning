from pathlib import Path
from scripts.spatial4R_arc import read,write_json,digest
from scripts.summarize_planar3R_holdout import table
root=Path(__file__).parent
cfg=read(root/"criteria.json")
rows=[]
eligible=[]
for g,ids in (("dev",[2,3]),("old",[3,4,5]),("new",range(5)),("reserve",cfg["indices"])):
    for i in ids:
        r=read(root/f"{g}{i}.json")
        assert r["criteria"]==digest(root/"criteria.json")
        a=r["replicates"]
        rows.append(dict(group=g,index=i,goals=r["goals"],nodes=r.get("nodes"),edges=r.get("edges"),
                        mean1=a[0]["mean"] if a else None,mean2=a[1]["mean"] if a else None,
                        share1=a[0]["fraction"] if a else None,share2=a[1]["fraction"] if a else None,
                        local=r.get("local",False),eligible=r["eligible"]))
        if r["eligible"]: eligible.append(i)
table(root/"probes.csv",rows)
decision=dict(eligible=eligible,pilot=eligible[0] if eligible else None,source=digest(root/"probes.csv"))
write_json(root/"decision.json",decision)
print(decision)
