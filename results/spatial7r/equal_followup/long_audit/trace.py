"""Cross-check IK results against refined locked-angle crossings on the traced SSMs."""
import json, csv
from pathlib import Path
import networkx as nx
import numpy as np
from scipy.optimize import least_squares
from scripts import spatial7R_model as arm
from scripts.spatial7R_post_failure_planner import slice_regions, chart_configuration
from scripts.planar3R_iris_regions import load_iris_checkpoint, polytope_adjacency
from scripts.planar3R_holdout import digest

arm.select_robot('equal')
out=Path(__file__).resolve().parent
runs=json.loads((out/'paths.json').read_text())
assert len(runs)==60 and all(r['status']=='success' for r in runs)
records=[]
roots=[]
for scene in (0,4):
    p=out.parent/str(scene)
    spec=json.loads((p/'protocol.json').read_text())
    goal=np.array(spec['goal'])
    branches,info=arm.compute_ssms(goal,reference=spec['reference'],attempts=32)
    assert info==spec['trace']
    traces=[arm.trace_ssm(b[0],goal,step=.0025,max_steps=16000) for b in branches]
    parents,_=load_iris_checkpoint(p/'raw.npz',expected_dimension=7)
    for r in runs:
        if r['scene']!=scene or r['ik_starts']!=256 or r['gcs_paths']!=400:continue
        assert digest(p/'recovery.json')==r['source']
        q,offset=chart_configuration(np.array(r['q']))
        j=r['joint']-1
        active=np.arange(7)!=j
        regions=slice_regions(parents,j+1,q[j])
        graph=nx.Graph()
        graph.add_nodes_from(range(len(regions)))
        graph.add_edges_from(polytope_adjacency(regions))
        reachable=set().union(*(nx.node_connected_component(graph,k) for k,reg in enumerate(regions) if reg.contains(q[active])))
        assert reachable
        def full(z):
            x=q.copy()
            x[active]=z
            return x
        found=[]
        for b in traces:
            assert b is not None
            v=b[:,j]-q[j]
            for k in np.flatnonzero(v[1:]*v[:-1]<=0):
                if abs(v[k+1]-v[k])>np.pi:continue
                fit=least_squares(lambda z:arm.pose_residual(full(z),goal),b[k,active],
                                  xtol=1e-13,gtol=1e-13,ftol=1e-13)
                x=full(arm.wrap(fit.x))
                assert np.linalg.norm(arm.pose_residual(x,goal))<1e-8
                if not any(np.linalg.norm(x-y)<1e-5 for y in found):found.append(x)
        targets=np.array([a['configuration'] for a in r['goals']])-offset
        key=dict(scene=scene,position=r['position'],joint=j+1)
        local=[]
        for x in found:
            ids=[k for k,reg in enumerate(regions) if reg.contains(x[active])]
            state=('collision' if not arm.collision_free(x,spec['obstacles']) else
                   'outside' if not ids else 'disconnected' if not reachable.intersection(ids) else 'connected')
            local.append(dict(**key,x=x.tolist(),state=state,direct=float(np.linalg.norm(x-q)),
                              in_solver=bool(np.min(np.linalg.norm(targets-x,axis=1))<1e-5)))
        roots+=local
        nearest=r['min_direct_distance']
        records.append(dict(**key,original_rad=r['original_rad'],nearest_rad=nearest,
            excess_pct=100*(r['original_rad']/nearest-1),trace_roots=len(found),
            connected=sum(a['state']=='connected' for a in local),
            missing=sum(a['state']=='connected' and not a['in_solver'] for a in local),
            **{'closer_'+s:sum(a['state']==s and a['direct']<nearest-1e-5 for a in local)
               for s in ['collision','outside','disconnected','connected']}))
assert len(records)==20
(out/'roots.json').write_text(json.dumps(roots,indent=2))
with (out/'trace.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=list(records[0]),lineterminator='\n')
    w.writeheader()
    w.writerows(records)
