"""Separate offline construction, task setup, prepared query and post-failure timings."""
import argparse
from collections import Counter
from pathlib import Path
import numpy as np
from scipy.stats import binomtest

from scripts.planar3R_ablation_audit import score
from scripts.planar3R_formal import METHODS, read, digest, write_json
from scripts.summarize_planar3R_holdout import summarize, table


def dist(xs):
    a = np.array(xs)
    return dict(n=len(a),mean=float(a.mean()),median=float(np.median(a)),
                p95=float(np.percentile(a,95)),maximum=float(a.max())) if len(a) else dict(n=0)


def offline(out):
    cfg = read(out/"protocol.json")
    assert digest(out/"intake.json")==cfg["intake"]
    screens = [read(f) for f in sorted((out/"intake").glob("*/screen.json"))]
    table(out/"screening.csv",[{k:r.get(k) for k in ("scene","accepted","reason","nodes","edges","targets","elapsed")}
                               for r in screens])
    data,locks = [],[]
    for s in cfg["scenes"]:
        folder = out/s["scene"]
        info = read(folder/"audit.json")["files"]["base"]
        evaluation = read(folder/"independent.json")
        design = read(out/"intake"/s["scene"]/"design.json")
        assert info["accepted"] and info["sha256"]==digest(folder/"base.npz")
        assert len(evaluation["rows"])==192 and len(design["rows"])==192
        assert not {tuple(t["q"]) for t in evaluation["rows"]}.intersection(tuple(t["q"]) for t in design["rows"])
        locks.extend(evaluation["rows"])
        data.append(dict(scene=s["scene"],initial_iris_s=info["base_seconds"],design_s=info["design_seconds"],
                         growth_s=info["growth_seconds"],safety_s=info["screen_seconds"],
                         audited_cover_s=sum(info[k+"_seconds"] for k in ("base","design","growth","screen")),
                         coverage=info["safety"]["coverage"],map_only_s=evaluation["map_seconds"],
                         preflight_graph_s=info["geometry_seconds"],nodes=info["nodes"],edges=info["edges"],
                         targets=info["targets"]))
    table(out/"offline.csv",data)
    checks = {m:score(locks,m,ref) for m,ref in zip(METHODS[1:],("ik","safe_ik","slice_connected"))}
    misses = [r for r in locks if r["grid"] and not r["connected"]]
    result = dict(intake=dict(Counter(r["reason"] for r in screens)),
                  excluded_worker_seconds=sum(r["elapsed"] for r in screens if not r["accepted"]),
                  construction={k:dist([r[k] for r in data]) for k in data[0] if k!="scene"},
                  map_checks=checks,misses=dict(total=len(misses),
                    uncovered=sum(not r["goal_covered"] for r in misses),
                    disconnected=sum(r["goal_covered"] and not r["slice_connected"] for r in misses),
                    interval=sum(r["slice_connected"] for r in misses)))
    for j in range(4):
        subset = [r for r in locks if j==0 or r["joint"]==j]
        result[str(j)] = {k:score(subset,k) for k in METHODS[1:]}
    write_json(out/"offline_summary.json",result)


def paired(ms,ref):
    # Resample whole tasks to keep all 30 locks on a path together.
    d = np.asarray(ms)-np.asarray(ref)
    rng = np.random.default_rng(357001)
    lo,hi = np.percentile(rng.choice(d,(20000,len(d))).mean(axis=1),[2.5,97.5])
    w,l = int((d>0).sum()),int((d<0).sum())
    return dict(n=len(d),wins=w,ties=len(d)-w-l,losses=l,delta_pp=float(d.mean()*100/30),
                bootstrap95_pp=[float(lo*100/30),float(hi*100/30)],
                sign_test_p=binomtest(w,w+l).pvalue if w+l else 1.)


def online(out):
    summarize(out)
    cfg = read(out/"protocol.json")
    data = [read(out/s["scene"]/"result.json") for s in cfg["scenes"]]
    matched = [d for d in data if all(m["success"] for m in d["methods"].values())]
    if not matched:
        raise ValueError("No common nominal successes")
    rows = []
    for d in data:
        info = read(out/d["scene"]/"audit.json")["files"]["base"]
        cover = sum(info[k+"_seconds"] for k in ("base","design","growth","screen"))
        for k,m in d["methods"].items():
            for key in ("geometry_sha256","hull_targets_sha256"):
                assert m[key]==info[key]
            assert m["geometry_cache_hit"]
            assert m["reliability_epsilon"]==cfg.get("epsilon_sweep",{}).get(k,.01)
            ts = m["recovery"]
            rows.append(dict(scene=d["scene"],method=k,success=m["success"],
                             setup_s=d["shared_setup_seconds"],query_s=m["total_seconds"],
                             setup_plus_query_s=d["shared_setup_seconds"]+m["total_seconds"],
                             cold_s=cover+d["shared_setup_seconds"]+m["total_seconds"],
                             stage1_s=m.get("stage1_seconds"),stage2_s=m.get("stage2_seconds"),
                             trials=len(ts),direct=sum(t.get("direct",False) for t in ts),
                             slice=sum(t["slice_success"] for t in ts),total=sum(t["success"] for t in ts)))
    table(out/"online.csv",rows)
    results = {}
    counts = {}
    for k in cfg["methods"]:
        rs = [r for r in rows if r["method"]==k]
        ts = [t for d in matched for t in d["methods"][k]["recovery"]]
        counts[k] = [sum(t["success"] for t in d["methods"][k]["recovery"]) for d in matched]
        results[k] = dict(query_s=dist([r["query_s"] for r in rs]),
                          setup_plus_query_s=dist([r["setup_plus_query_s"] for r in rs]),
                          cold_s=dist([r["cold_s"] for r in rs]),
                          recovery_ms=dist([1000*t["total_online_seconds"] for t in ts]),
                          successful_recovery_ms=dist([1000*t["total_online_seconds"] for t in ts if t["success"]]),
                          slice_ms=dist([1000*t["slice_seconds"] for t in ts]),
                          grid_when_called_ms=dist([1000*t["fallback_seconds"] for t in ts if "fallback_seconds" in t]),
                          direct=sum(t.get("direct",False) for t in ts),
                          scheduled=30*len(rs),all_successes=sum(r["total"] for r in rs),
                          failures=dict(Counter(t["status"] for t in ts if not t["success"])))
    result = dict(setup_s=dist([d["shared_setup_seconds"] for d in data]),methods=results)
    if "connected" in counts:
        result["connected_vs"] = {k:paired(counts["connected"],v) for k,v in counts.items() if k!="connected"}
        result["length_baseline_beaten"] = sum(min(m["path_length"] for m in d["methods"].values())
            < d["methods"]["length"]["path_length"]-1e-5 for d in matched)
    write_json(out/"online_summary.json",result)


def sweep(out):
    online(out/"sweep")
    rows = []
    for s in read(out/"protocol.json")["scenes"]:
        a,b = [read(f/s["scene"]/"result.json")["methods"] for f in (out,out/"sweep")]
        ms = dict(length=a["length"],**b,connected=a["connected"])
        for key in ("geometry_sha256","hull_targets_sha256"):
            assert len({v[key] for v in ms.values()})==1
        if all(v["success"] for v in ms.values()):
            rows.append(ms)
    data = []
    for k in rows[0]:
        plans = [r[k] for r in rows]
        ts = [t for m in plans for t in m["recovery"]]
        data.append(dict(method=k,epsilon=plans[0]["reliability_epsilon"] if k!="length" else None,
                         tasks=len(plans),mean_length=float(np.mean([m["path_length"] for m in plans])),
                         trials=len(ts),slice=sum(t["slice_success"] for t in ts),
                         total=sum(t["success"] for t in ts),grid=sum("fallback_seconds" in t for t in ts)))
    table(out/"tradeoff.csv",data)


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out",type=Path)
    parser.add_argument("phase",choices=("offline","online","sweep"))
    args = parser.parse_args()
    globals()[args.phase](args.out)
