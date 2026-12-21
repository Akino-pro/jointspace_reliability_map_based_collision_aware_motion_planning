"""Cross frozen nominal paths with original and augmented recovery covers."""
import argparse
import csv
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import resource
import time
from unittest.mock import patch

import numpy as np
from pydrake.solvers import MosekSolver

from gcs.linear import LinearGCS
from scripts.planar3R_collision import link_points
from scripts.planar3R_equal_failure_benchmark import bounded_fallback, DEFAULT_FALLBACK_SECONDS
from scripts.planar3R_iris_regions import load_iris_checkpoint
from scripts.planar3R_obstacle_benchmark import write_json
from scripts.planar3R_obstacle_rerun import FRACTIONS, GAP, METHODS, solve_with_shared_tolerance
from scripts.planar3R_post_failure_planner import plan_after_failure
from scripts.planar3R_saved_path_audit import check
from scripts.planar3R_vcc_batch import PILOTS, ROOT

BASE = ROOT/"formal_connected_v1"
COVERS = ("08", "10")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def frozen_trials(method):
    """Verify the archived lock positions against the path's cumulative arc length."""
    path = np.asarray(method["waypoints"])
    arc, idx = np.unique(np.r_[0., np.cumsum(np.linalg.norm(np.diff(path,axis=0),axis=1))],
                         return_index=True)
    trials = method["recovery"]
    keys = [(j,f) for j in (1,2,3) for f in FRACTIONS]
    data = {(t["failed_joint"],t["progress_fraction"]):t for t in trials}
    if not method["success"] or len(trials)!=30 or set(data)!=set(keys):
        raise ValueError("Expected 30 unique locks on a successful path")
    for j,f in keys:
        t = data[j,f]
        q = [float(np.interp(arc[-1]*f,arc,col)) for col in path[idx].T]
        if not np.allclose(q,t["failure_configuration"],atol=1e-12,rtol=0) or t["locked_angle"]!=t["failure_configuration"][j-1]:
            raise ValueError("Archived failure state differs from nominal path")
        yield t


def checked_covers(backend, scene):
    paths, covers = {}, {}
    for key in COVERS:
        folder = BASE/f"vcc_pilot_{key}"
        p = folder/backend/f"{scene}.npz"
        audit = json.loads((folder/"audit"/f"{scene}_{backend}.json").read_text())
        if not audit["metrics"]["screen_pass"] or digest(p)!=audit["checkpoint_sha256"]:
            raise ValueError(f"Unverified checkpoint {p}")
        paths[key] = p
        covers[key] = load_iris_checkpoint(p)
    original, a = covers["08"]
    augmented, b = covers["10"]
    if (a["model"] != b["model"] or b["bridge"]["source_sha256"]!=digest(paths["08"])
            or len(augmented)!=len(original)+int(b["bridge"]["status"]=="bridged")
            or any(not np.array_equal(x.A,y.A) or not np.array_equal(x.b,y.b)
                   for x,y in zip(original,augmented))):
        raise ValueError("Bridge must preserve all original parents")
    return paths,a["model"],len(augmented)>len(original)


def solve(t, path, goal, optimize_slice=False):
    began = time.monotonic()
    r = plan_after_failure(t["failure_configuration"],t["failed_joint"],goal,checkpoint_path=path,optimize_slice=optimize_slice)
    r.update(progress_fraction=t["progress_fraction"],slice_success=r["success"],
             slice_seconds=r["total_seconds"],slice_status=r["status"])
    bounded_fallback(r,DEFAULT_FALLBACK_SECONDS)
    r["total_online_seconds"] = time.monotonic()-began
    for field in ("failed_joint","failure_configuration","locked_angle","goal_point",
                  "planning_chart_configuration","collision_free_ik_solutions"):
        if r.get(field)!=t.get(field):
            raise ValueError(f"Changed replay field {field}")
    return r


def validate(r, model):
    if not r["success"]:
        return
    path = np.array(r["waypoints"])
    j = r["failed_joint"]-1
    if (np.max(np.abs(path[:,j]-r["locked_angle"]))>1e-8
            or np.linalg.norm(path[0]-r["failure_configuration"])>1e-6
            or np.linalg.norm(link_points(path[-1],model["link_lengths"])[-1]-r["goal_point"])>1e-6
            or check(path,model)!="passed"):
        raise ValueError("Recovery path failed the independent check")


def describe(trials):
    seconds = np.array([t["total_online_seconds"] for t in trials])
    return dict(trials=len(trials),slice=sum(t["slice_success"] for t in trials),
                attempts=sum("fallback_seconds" in t for t in trials),
                rescued=sum(t.get("fallback_status")=="success" for t in trials),
                timeouts=sum(t.get("fallback_status")=="time_budget_exceeded" for t in trials),
                total=sum(t["success"] for t in trials),
                median_ms=float(np.median(seconds)*1000),p95_ms=float(np.percentile(seconds,95)*1000),
                max_ms=float(seconds.max()*1000))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    out = parser.parse_args().output
    if os.environ.get("PLANAR3R_MOSEK_THREADS") != "2":
        parser.error("Use PLANAR3R_MOSEK_THREADS=2 for this comparison")
    license_handle = MosekSolver().AcquireLicense()
    if license_handle is None:
        raise RuntimeError("MOSEK license unavailable")
    out.mkdir(parents=True,exist_ok=False)
    protocol = dict(nominal_sources=list(COVERS),recovery_covers=list(COVERS),
                    fallback_seconds=DEFAULT_FALLBACK_SECONDS,relative_gap=GAP,threads=2,
                    versions={k:importlib.metadata.version(k) for k in ("drake","mosek","numpy","scipy")},
                    order="Alternate first cover at each lock, invert for second method",
                    script_sha256=digest(Path(__file__)),inputs={})
    rows, pairs = [], []
    with patch.object(LinearGCS,"solveGCS",solve_with_shared_tolerance):
        for backend in ("np2","zo"):
            for scene in PILOTS:
                paths,model,changed = checked_covers(backend,scene)
                for path in paths.values():
                    protocol["inputs"][str(path)] = digest(path)
                for nominal in COVERS if changed else ("08",):
                    src = BASE/f"vcc_pilot_{nominal}"/f"online_{backend}"/f"{scene}.json"
                    d = json.loads(src.read_text())
                    if not d["complete"] or d["obstacles"]!=model["obstacles"] or d["scene"]!=scene:
                        raise ValueError(src)
                    protocol["inputs"][str(src)] = digest(src)
                    write_json(out/"protocol.json",protocol)
                    for mi,method in enumerate(METHODS):
                        m = d["methods"][method]
                        if check(m["waypoints"],model)!="passed":
                            raise ValueError("Nominal path failed segment checks")
                        group = dict(scene=scene,backend=backend,method=method,nominal=nominal)
                        trials = {k:[] for k in COVERS}
                        for i,t in enumerate(frozen_trials(m)):
                            order = COVERS if (i+mi)%2==0 else COVERS[::-1]
                            for key in order:
                                trials[key].append(solve(t,paths[key],d["goal"]))
                            pair = dict(group,joint=t["failed_joint"],progress=t["progress_fraction"],
                                        first=order[0],archived_slice=t["slice_success"],archived_total=t["success"])
                            for key in COVERS:
                                r = trials[key][-1]
                                for field in ("slice_success","slice_status","fallback_status","success","total_online_seconds"):
                                    pair[f"{field}_{key}"] = r.get(field)
                            pairs.append(pair)
                        for key in COVERS:
                            rows.append(dict(group,recovery=key,**describe(trials[key])))
                        write_json(out/f"{scene}_{backend}_{method}_{nominal}.json",
                                   dict(group,source=str(src),waypoints=m["waypoints"],recovery=trials))
                        for key in COVERS:
                            for r in trials[key]:
                                validate(r,model)
                        print("CHECKED",group,rows[-2]["total"],rows[-1]["total"],flush=True)
    for filename,data in (("summary.csv",rows),("paired.csv",pairs)):
        with (out/filename).open("w",newline="") as f:
            writer = csv.DictWriter(f,fieldnames=list(data[0]))
            writer.writeheader()
            writer.writerows(data)
    write_json(out/"complete.json",dict(pairs=len(pairs),solves=2*len(pairs),
               validated_recoveries=sum(r["total"] for r in rows),
               peak_rss_kib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss))


if __name__=="__main__":
    main()
