"""Matched best of four on a shared, verified graph. Selection precedes lock replay."""
import sys
from pathlib import Path
from unittest.mock import patch
import numpy as np
from scripts import spatial4R_pilot as pilot
from scripts.spatial4R_equal import arm,read,digest,write_json,METHODS,replay
from scripts.spatial4R_pilot_replay import certify
from scripts.spatial4R_arc import interpolate,validate,recover,FRACTIONS
root=Path(__file__).parent
arm.select_robot("equal")
i=sys.argv[1]
folder=root/"expanded"/i
protocol=read(root/"protocol.json")
spec=protocol["tasks"][int(i)]
cfg,path,ps,obs,start,goal=pilot.inputs(folder)
assert protocol["dh"]==arm.PARAMETERS and spec["seeds"]==cfg["seeds"] and spec["obstacles"]==obs
assert not any(r["bad"] for r in read(folder/"coverage.json").values())
screen=read(root/f"new{i}.json")
assert screen["eligible"] and screen["cover"]==digest(path)
geo=pilot.geometry(folder)
assert screen["graph"]==geo[0]["geometry_sha256"] and screen["targets"]==geo[0]["target_sha256"]
# Reuse only deterministic stage-one calls for identical weights and seed.
from scripts import planar3R_two_stage_gcs_planner as planner
from copy import deepcopy
original=planner.solve_target_sets
cache={}
def reuse(*args,**kwargs):
    if "validated" in sys.argv[2:]:
        kwargs["validate_rounded"]=True
    if kwargs.get("candidate_region_routes") is not None:
        return original(*args,**kwargs)
    key=(tuple(args[4]),kwargs["rounding_seed"],kwargs["max_rounded_paths"],kwargs["max_rounding_trials"])
    if key not in cache:
        answer=original(*args,**kwargs)
        cache[key]=deepcopy((answer,kwargs["diagnostics"]))
        return answer
    answer,diagnostics=deepcopy(cache[key])
    kwargs["diagnostics"].update(diagnostics,stage1_reused=True)
    return answer
def query(key,methods,budget,seeds):
    f=folder/(key+".json")
    if not f.exists() or set(read(f)["methods"])!=set(methods):
        with patch.object(pilot,"geometry",return_value=geo), patch.object(planner,"solve_target_sets",reuse):
            pilot.solve(folder,methods=methods,budget=budget,filename=f.name,rounding_seeds=seeds,epsilon=protocol["epsilon"])
    a=read(f)
    assert a["cover_sha256"]==digest(path)
    assert a["failure_probabilities"]==protocol["lock_probabilities"]
    for k in ("geometry_sha256","target_sha256"):
        assert a["stats"][k]==geo[0][k]
    for name,m in a["methods"].items():
        for j,k in enumerate(("solver_settings","stage2_solver_settings")):
            s=m[k]
            assert [s["max_rounded_paths"],s["max_rounding_trials"]]==budget and s["rounding_seed"]==seeds[j]
        if m["success"]:
            x=np.array(m["waypoints"])
            assert certify(x,obs) and np.linalg.norm(x[0]-start)<1e-6 and np.linalg.norm(arm.position(x[-1])-goal)<1e-6
            assert m["cost_valid"] and m["graph_membership_valid"]
            ds=np.linalg.norm(np.diff(x,axis=0),axis=1)
            w=[1 if name=="length" else 1.01-geo[1][k].scores[name] for k in m["region_route"]]
            assert abs(ds@w-m["cost"])<1e-6
    return a
if len(sys.argv)>2 and sys.argv[2]=="second":
    for pair in ("10","11"):
        result=query("parallel"+pair,METHODS,protocol["budget"],list(map(int,pair)))
        # Publish complete results only. The primary worker skips completed files.
        try:
            (folder/(pair+".json")).hardlink_to(folder/("parallel"+pair+".json"))
        except FileExistsError:
            print("Primary already started",pair)
elif len(sys.argv)>2 and sys.argv[2]=="high":
    m=query("high",["length"],protocol["length_check"],[0,0])["methods"]["length"]
    assert m["success"]
    rows=[]
    for q in interpolate(np.array(m["waypoints"]),FRACTIONS):
        for j in range(4):
            t=recover(q,j,goal,path,obs,direct=False)
            validate(t,q,j,goal,obs)
            rows.append(t)
    write_json(folder/"high_locks.json",dict(source=digest(folder/"high.json"),rows=rows))
else:
    pairs=protocol["pairs"]
    data={p:query(p,METHODS,protocol["budget"],list(map(int,p))) for p in pairs}
    chosen={}
    for name in METHODS:
        valid=[p for p in pairs if data[p]["methods"][name]["success"]]
        if not valid: raise RuntimeError("All seeds failed for "+name)
        chosen[name]=min(valid,key=lambda p:data[p]["methods"][name]["cost"])
    out=dict(data["00"],selection=chosen,methods={n:data[p]["methods"][n] for n,p in chosen.items()},
             sources={p:digest(folder/(p+".json")) for p in pairs},protocol=digest(root/"protocol.json"))
    write_json(folder/"nominal.json",out)
    print("Selected",chosen,flush=True)
    replay(folder,"online")
