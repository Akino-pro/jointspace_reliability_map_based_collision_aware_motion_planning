"""Check the pilot against the previous NP reference without pooling covers."""
from pathlib import Path
import csv
import json

root = Path(__file__).parent
methods = ("reliability","length_only")
scenes = ("circle_direct_01","rectangle_passage_01")
expected = {(j,i/11) for j in (1,2,3) for i in range(1,11)}
rows = []
for backend,folder in [("np",root.parent/"np"),("np2",root/"online_np2"),("zo",root/"online_zo")]:
    assert (folder/"exit_code.txt").read_text().strip()=="0"
    protocol = json.loads((folder/"protocol.json").read_text())
    assert protocol["connectivity_map"] and protocol["require_goal_sample"]
    assert protocol["relative_conic_gap"]==1e-4 and protocol["stage_budgets"]==[100,150]
    assert protocol["fallback_seconds"]==.5
    if backend != "np":
        assert protocol["scenes"]==list(scenes)
        samples = list(csv.DictReader((folder/"memory.csv").open()))
        print(backend, "service peak GiB",max(float(s["service_gib"]) for s in samples),
              "min available GiB", min(float(s["available_gib"]) for s in samples))
    paths = 0
    for scene in scenes:
        d=json.loads((folder/f"{scene}.json").read_text())
        assert d["complete"]
        a,b=[d["methods"][k] for k in methods]
        assert not a["geometry_cache_hit"] and b["geometry_cache_hit"]
        for key in ("region_count","edge_count","hull_targets_sha256"):
            assert a[key]==b[key]
        for k in methods:
            m=d["methods"][k]
            assert m["mosek_threads"]==2 and m["success"]
            t=m["recovery"]
            assert len(t)==30 and {(x["failed_joint"],x["progress_fraction"]) for x in t}==expected
            recovered=sum(x["success"] for x in t)
            paths += 1+recovered
            rows.append(dict(cover=backend,scene=scene,method=k,edges=m["edge_count"],
                             pure=sum(x["slice_success"] for x in t),total=recovered,trials=len(t),
                             length=m["path_length"],stage1=m["stage1_seconds"],stage2=m["stage2_seconds"]))
    if backend!="np":
        verified=list(csv.DictReader((folder/"paths.csv").open()))
        assert len(verified)==paths and all(r["status"]=="passed" for r in verified)
        print(backend,paths,"paths passed")
with (root/"comparison.csv").open("w",newline="") as stream:
    writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
