"""Diagnostic only. Increase IK starts for predicted-positive replay failures."""
import json
from pathlib import Path
import numpy as np
from scripts import spatial7R_model as arm
from scripts.spatial7R_post_failure_planner import plan_after_failure

arm.select_robot('equal')
root = Path(__file__).resolve().parent
out = []
for file in sorted(root.glob('*/summary.json')):
    p = file.parent
    cfg = json.loads((p/'protocol.json').read_text())
    goal = np.array(cfg['goal'])
    obs = cfg['obstacles']
    for row in json.loads((p/'recovery.json').read_text())['rows']:
        if not row['predicted'] or row['success']:
            continue
        q = np.array(row['q'])
        j = row['joint']
        result = plan_after_failure(q, j, goal, checkpoint_path=p/'raw.npz',
                                    max_paths=100, max_trials=150, ik_max_starts=256)
        if result['success']:
            x = np.array(result['waypoints'])
            assert result['collision_free'] and arm.validate_path(x,obs,spacing=.001)[0]
            assert np.linalg.norm(x[0]-q)<1e-6 and max(abs(x[:,j-1]-q[j-1]))<1e-7
            assert np.linalg.norm(arm.pose_residual(x[-1],goal))<1e-6
        out.append(dict(scene=int(p.name), method=row['method'], index=row['index'], joint=j,
                        original=row['status'], starts=256, status=result['status'],
                        success=result['success'], connected_goals=result.get('connected_goal_count'),
                        waypoints=result.get('waypoints'), seconds=result['total_seconds']))
(root/'diagnostic.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
print(len(out),sum(x['success'] for x in out))
