from pathlib import Path
import csv,json,statistics,hashlib
root=Path(__file__).parent
def read(path):
    return json.loads(path.read_text())
def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
def trials(folder,suffix=""):
    f=folder/("nominal"+suffix+".json")
    data=read(f)
    replay=read(folder/("online"+suffix+".json"))
    assert sha(f)==replay["source"] and not replay["direct_fallback"]
    assert sha(folder/"expanded.npz")==data["cover_sha256"]
    assert data["failure_probabilities"]==[.25]*4 and data["epsilon"]==.01
    assert all(r["joint"]==r["trial"]["failed_joint"] for r in replay["rows"])
    locks={(r["method"],r["joint"],r["position"]):r["trial"]["success"] for r in replay["rows"]}
    assert len(locks)==len(replay["rows"])==160
    return data,locks
def save(name,rows):
    with (root/name).open("w") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
rows=[]
offline=[]
for i in range(4):
    src=root.parent/"equal_02"/str(i)
    dst=root/"expanded"/str(i)
    cfg=read(dst/"cover.json")
    cov=read(dst/"coverage.json")
    offline.append(dict(scene=i,kind=cfg["design"]["kind"],prior=cfg["prior_hits"],after=cfg["final_hits"],
        total=cfg["goal_samples"],seconds_accepted_attempt=cfg["additional_s"],
        local=cov["local"]["covered"]/cov["local"]["free"],global_rate=cov["global"]["covered"]/cov["global"]["free"]))
    for label,folder in [("low",src),("high",root/"original_high"/str(i)),("replanned",root/"replanned"/str(i)),("expanded_high",root/"expanded_high"/str(i))]:
        if not (folder/"online.json").exists() or len(read(folder/"online.json")["rows"])!=160:
            raise RuntimeError(f"Incomplete run {i} {label}")
        data,locks=trials(folder)
        fixed=locks
        if label in ("low","high"):
            fdata,fixed=trials(dst,"_fixed_"+label)
            def configs(f):
                return {(r["method"],r["joint"],r["position"]):r["trial"]["failure_configuration"]
                        for r in read(f)["rows"]}
            assert configs(folder/"online.json")==configs(dst/("online_fixed_"+label+".json"))
            assert fdata["methods"]==data["methods"] and fixed.keys()==locks.keys()
        for method,m in data["methods"].items():
            keys=[k for k in locks if k[0]==method]
            assert m["success"] and len(keys)==40
            rows.append(dict(scene=i,run=label,method=method,success=sum(locks[k] for k in keys),
              gain=sum(fixed[k] and not locks[k] for k in keys),lost=sum(locks[k] and not fixed[k] for k in keys),
              length=m["length"],query_s=m["query_s"],setup_s=data["stats"]["setup_s"],cost=m["cost"]))
for label in ("low","high","replanned","expanded_high"):
    for m in ("length","kinematic","collision","connected"):
        rs=[r for r in rows if r["run"]==label and r["method"]==m]
        if not rs: continue
        print(label,m,[r["success"] for r in rs],*[sum(r[k] for r in rs) for k in ("success","gain","lost")],
              *[round(statistics.mean(r[k] for r in rs),4) for k in ("length","query_s","setup_s")])
assert len(rows)==64 and len(offline)==4
save("offline.csv",offline)
save("comparisons.csv",rows)
