"""Bounded shared-graph pilot. All methods use identical full-pose targets."""
import json, sys, math
from pathlib import Path
from time import perf_counter
import numpy as np
from scripts import spatial7R_model as arm
from scripts.spatial7R_refinement import map_inputs
from scripts.planar3R_ablation_maps import partition_masks,face_edges,METHODS
from scripts.spatial7R_two_stage_gcs_planner import (region_bounds,load_iris_checkpoint,
    build_envelopes, intersect_envelopes, project_to_local_ssm,compare_goal_sets,
    graph_task_fingerprint,hull_targets_fingerprint,scene_metadata)
arm.select_robot("equal")
import os
out=Path(os.environ.get("EQUAL7R_OUTPUT",Path(__file__).parent))
read=lambda f:json.loads((out/f).read_text())
def save(name,data):
    (out/name).write_text(json.dumps(data,indent=2,allow_nan=False))
cfg=read('protocol.json')
assert cfg['robot']==arm.PARAMETERS and not read('check.json')['collisions']
start,goal,g=map(np.array,[cfg['start'],cfg['goal'],cfg['reference']])
obs=cfg['obstacles']
parents,meta=load_iris_checkpoint(out/'raw.npz',expected_dimension=7)
assert meta['model']==scene_metadata(obs)
t=perf_counter()
branches,trace=arm.compute_ssms(goal,reference=g,attempts=32)
assert trace==cfg['trace']
step=cfg.get('map_step',arm.SSM_TRACE_STEP)
samples,(kin,free,reach)=map_inputs(parents,branches,goal,obs,step)
safe=[x for b in samples for x in b[:-1] if arm.collision_free(x,obs)]
# Added parents are available for recovery only. Keep the same nominal domain.
all_parents=parents
parents=parents[:cfg.get('nominal_parents',len(parents))]
stats=dict(map_step=step,safe=len(safe),hits=sum(any(p.contains(x) for p in all_parents) for x in safe),
           map_s=perf_counter()-t,branches=len(branches),global_boxes=[],local_boxes=[])
# Restrict nominal planning only. Keep the full cover for prediction and recovery.
from scripts.planar3R_iris_regions import ReliablePolytope
pad=.002
lo=np.minimum(start,g)-pad
hi=np.maximum(start,g)+pad
domains=[ReliablePolytope(np.vstack([p.A,np.eye(7),-np.eye(7)]),np.r_[p.b,hi,-lo]) for p in parents]
stats.update(nominal_pad=pad)
for i,p in enumerate(domains):
    bounds=region_bounds(p)
    counts=[]
    for j,(lo,hi) in enumerate(bounds):
        cuts={v for ranges in (kin[j],free[j],reach[j][i]) for a,b in ranges if b-a>1e-10 for v in (a,b) if -np.pi<v<np.pi}
        counts.append((1+len(cuts),1+sum(lo<=v<=hi for v in cuts)))
    for key,col in zip(('global_boxes','local_boxes'),zip(*counts)):
        stats[key].append(int(math.prod(col)))
print(stats)
save('geometry.json',stats)
if sum(stats['local_boxes'])>600:sys.exit('Box budget exceeded')
regions=partition_masks(domains,kin,free,reach,arm.reliability_lookup(),box_limit=600,parent_bounds=region_bounds)
print('nodes',len(regions))
if not 0<len(regions)<=160:sys.exit('Node budget exceeded')
edges=face_edges(regions)
print('edges',len(edges))
if len(edges)>900:sys.exit('Edge budget exceeded')
env=build_envelopes(branches,.025,arc_spacing=.044,refine_sample=lambda q:arm.refine_ik(q,goal))
targets=[a for a in intersect_envelopes(env,regions)
         if any(regions[a['region']].contains(x) and arm.collision_free(x,obs)
                and np.linalg.norm(arm.pose_residual(x,goal))<1e-7 for x in env[a['envelope']].samples)]
stats.update(nodes=len(regions),edges=len(edges),targets=len(targets),
             graph=graph_task_fingerprint(regions,edges,start,[1.]*len(regions),goal.tolist()),
             hulls=hull_targets_fingerprint(targets),setup_s=perf_counter()-t,
             differing_nodes=sum(r.scores['collision']!=r.scores['connected'] for r in regions))
if not 0<len(targets)<=64:sys.exit('Target budget exceeded')
if (out/'pruning.json').exists():
    from scripts.gcs_representative_pruning import prune_shared_paths
    baseline=json.loads((Path(__file__).parent/'geometry.json').read_text())
    if 'map_step' not in cfg:
        assert all(stats[k]==baseline[k] for k in ('graph','hulls','nodes','edges'))
    else:
        original=json.loads((Path(__file__).parent/'protocol.json').read_text())
        assert all(cfg[k]==v for k,v in original.items())
    objectives={m:[1. if m=='length' else 1.01-r.scores[m] for r in regions] for m in METHODS}
    regions,edges,targets,pruning=prune_shared_paths(regions,edges,start,targets,objectives,**read('pruning.json'))
    save('retained.json',pruning)
    stats.update(input_graph=stats['graph'],input_hulls=stats['hulls'],pruning_s=pruning['seconds'],
                 graph=graph_task_fingerprint(regions,edges,start,[1.]*len(regions),goal.tolist()),
                 hulls=hull_targets_fingerprint(targets),nodes=len(regions),edges=len(edges),
                 differing_nodes=sum(r.scores['collision']!=r.scores['connected'] for r in regions))
print(stats)
save('geometry.json',stats)
if '--solve' not in sys.argv: sys.exit(0)
task=dict(id=dict(type='full_pose_SE3',goal=goal.tolist()),dimension=6,
          residual=lambda q:arm.pose_residual(q,goal),jacobian=lambda q:arm.residual_jacobian(q,goal))
settings=dict(max_rounded_paths=100,max_rounding_trials=150,rounding_seed=0,solver_backend='mosek',
              mosek_threads=1,mosek_solve_form='primal',retain_rounded_results=False,validate_rounded=True)
results={}
for method in METHODS:
    weights=[1. if method=='length' else 1.01-r.scores[method] for r in regions]
    began=perf_counter()
    m=compare_goal_sets(regions,edges,start,targets,env,weights,settings,settings,task,
        lambda p,e,r:project_to_local_ssm(p,e,r,np.zeros(6),obs,arm.LINK_RADIUS,
            position=lambda q:arm.pose_residual(q,goal),collision_free=lambda q:arm.collision_free(q,obs)),
        lambda x:arm.validate_path(x,obs),union_hulls=True)['union_hull_baseline']
    m['query_s']=perf_counter()-began
    assert m['hull_targets_sha256']==stats['hulls']
    if m['success']:
        x=np.asarray(m['waypoints'])
        assert m['cost_valid'] and m['graph_membership_valid']
        assert arm.validate_path(x,obs,spacing=.001)[0] and np.linalg.norm(x[0]-start)<1e-6
        assert np.linalg.norm(arm.pose_residual(x[-1],goal))<1e-6
        m['length']=float(np.linalg.norm(np.diff(x,axis=0),axis=1).sum())
    results[method]=m
    print(method,m['status'],m['query_s'])
    save('nominal.json',dict(graph=stats['graph'],methods=results))
