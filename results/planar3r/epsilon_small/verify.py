"""Reconstruct the locks and recheck every stored IRIS-only success."""
import json
from pathlib import Path
from scripts.planar3R_holdout import check,load_iris_checkpoint
from scripts.planar3R_recovery_bridge_replay import frozen_trials,validate

root=Path(__file__).resolve().parent
base=root.parent/'formal_d12_30'
def read(p):
    return json.loads(p.read_text())
n=locks=successes=0
for s in read(root/'protocol.json')['scenes']:
    p=root/s['scene']
    _,meta=load_iris_checkpoint(p/'base.npz')
    model=meta['model']
    data=read(p/'result.json')
    assert data['complete']
    old=read(base/p.name/'result.json')['methods']['connected']
    for m in [old,*data['methods'].values()]:
        if not m['success']:
            assert not m['recovery']
            continue
        n+=1
        assert check(m['waypoints'],model)=='passed'
        for row in frozen_trials(m):
            locks+=1
            if row['slice_success']:
                validate(row,model)
                successes+=1
assert n*30==locks
print('Verified',n,'plans,',locks,'locks and',successes,'successful recoveries.')
