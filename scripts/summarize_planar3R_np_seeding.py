"""Summarize offline seed policies without pooling repeated caps as independent data."""
import argparse
import csv
import json
from pathlib import Path
from statistics import mean

from scripts.planar3R_np_seeding import BUDGETS, CONFIG, SOURCE, digest, load_iris_checkpoint


def read(path):
    return json.loads(path.read_text())


def table(path,rows):
    with path.open("w",newline="") as f:
        w = csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def main(out,followup=False):
    caps = {"filtered":[12,16,24]} if followup else {"A":[0],**{k:BUDGETS for k in "BCD"}}
    prefix = "filtered_" if followup else ""
    assert read(out/"protocol.json")==CONFIG
    scenes = read(SOURCE/"protocol.json")["scenes"]
    design,evaluation = set(),set()
    records = []
    for s in scenes:
        folder = out/s["scene"]
        for data,group in ((design,"design"),(evaluation,"evaluation")):
            data.update(tuple(r["q"]) for r in read(folder/f"{group}.json")["rows"])
        prior = {}
        _,raw = load_iris_checkpoint(SOURCE/s["scene"]/"raw.npz")
        for policy in caps:
            for n in caps[policy]:
                label = f"{policy}{n}"
                path = SOURCE/s["scene"]/"base.npz" if policy=="A" else folder/f"{label}.npz"
                r = read(folder/f"{label}_audit.json")
                geom = read(folder/f"{label}_graph.json")
                assert digest(path)==r["sha256"]==geom["sha256"]
                assert digest(folder/"evaluation.json")==r["sample_sha256"]
                assert r["n"]==192 and r["policy"]==policy and r["budget"]==n
                ps,_ = load_iris_checkpoint(path)
                if policy in prior:
                    import numpy as np
                    assert len(prior[policy])<=len(ps)
                    assert all(np.array_equal(x.A,y.A) and np.array_equal(x.b,y.b)
                               for x,y in zip(prior[policy],ps))
                prior[policy]=ps
                for j,d in enumerate(r.pop("joints"),1):
                    r[f"tp{j}"] = d["tp"]
                    r[f"fn{j}"] = d["fn"]
                base = read(folder/"A0_audit.json")["predictions"]
                r["new"] = sum(b and not a for a,b in zip(base,r["predictions"]))
                r["lost"] = sum(a and not b for a,b in zip(base,r["predictions"]))
                r.pop("predictions")
                r.pop("exact")
                r.update(geom,base_seconds=raw["generation_seconds"])
                r["extra_seconds"] = r["added_seconds"]+r["design_seconds"]
                records.append(r)
    assert len(design)==len(evaluation)==384 and not design.intersection(evaluation)
    table(out/(prefix+"scenes.csv"),records)
    rows = []
    for key in caps:
        for n in caps[key]:
            group = [r for r in records if r["policy"]==key and r["budget"]==n]
            def total(k):
                return sum(r[k] for r in group)
            tp,fp,fn = map(total,("tp","fp","fn"))
            row = dict(policy=key,budget=n,passed=total("passed"),scenes=len(group),
                       regions_min=min(r["regions"] for r in group),regions_max=max(r["regions"] for r in group),
                       tp=tp,fp=fp,fn=fn,precision=tp/(tp+fp),recall=tp/(tp+fn),
                       new=total("new"),lost=total("lost"),mismatch=total("mismatch"),uncovered=total("uncovered"),disconnected=total("disconnected"),
                       max_edges=max(r["edges"] for r in group))
            for j in range(1,4):
                hits = total(f"tp{j}")
                row[f"recall{j}"] = hits/(hits+total(f"fn{j}"))
            for k in ("coverage","goal_coverage","extra_seconds","interval_seconds","graph_seconds","nodes","edges"):
                row[k] = mean(r[k] for r in group)
            rows.append(row)
            print(key,n,row["passed"],tp,fp,fn,*(round(row[k],3) for k in
                  ("coverage","recall","recall3","extra_seconds","edges","max_edges","mismatch")))
    table(out/(prefix+"summary.csv"),rows)
    if followup:
        from scripts.planar3R_ablation_audit import score
        samples = []
        for scene in scenes:
            folder = out/scene["scene"]
            check = read(folder/"repeat"/"check.json")
            for k,v in check["results"].items():
                assert read(folder/f"{k}_audit.json")["sha256"]==v["sha256"]
            samples.extend(check["rows"])
        qs = {tuple(r["q"]) for r in samples}
        assert len(qs)==384 and not qs.intersection(design|evaluation)
        table(out/"repeat_summary.csv",[
            dict(policy=k,joint=j,**score([r for r in samples if not j or r["joint"]==j],k))
            for k in ("A0","filtered12","filtered16","filtered24") for j in range(4)])


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out",type=Path)
    parser.add_argument("--followup",action="store_true")
    args = parser.parse_args()
    main(args.out,args.followup)
