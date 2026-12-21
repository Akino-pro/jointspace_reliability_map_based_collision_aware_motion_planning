"""Rebuild tables and figure from restored formal data, without changing any plans."""
from pathlib import Path
import json,csv
import numpy as np
import matplotlib.pyplot as plt
out=Path(__file__).resolve().parent
base=out.parent
methods=['length','kinematic','collision','connected']
def read(p):return json.loads(p.read_text())
def rows(p):
    with p.open() as f:return list(csv.DictReader(f))
def table(name,data):
    with (out/name).open('w') as f:
        w=csv.DictWriter(f,fieldnames=data[0],lineterminator='\n')
        w.writeheader();w.writerows(data)
p=base/'planar3r/formal_d12_30'
scenes=[]
for r in rows(p/'offline.csv'):
    d=read(p/r['scene']/'result.json')
    assert d['complete']
    scenes.append((r['scene'],float(r['audited_cover_s']),d['shared_setup_seconds'],d['methods']))
four=[]
for batch in ['equal_formal','equal_formal_b']:
    root=base/'spatial4r'/batch
    for i in read(root/'decision.json')['eligible']:
        f=root/'expanded'/str(i)
        off,=rows(root/f'offline{i}.csv')
        d=read(f/'online.json')
        assert not d['direct_fallback']
        ms={}
        for r in rows(root/f'result{i}.csv'):
            ts=[dict(x['trial'],progress_fraction=x['position']) for x in d['rows'] if x['method']==r['method']]
            assert sum(t['success'] for t in ts)==int(r['success']) and r['planned']=='True'
            ms[r['method']]=dict(success=True,path_length=float(r['length']),total_seconds=float(r['query_s']),recovery=ts)
        four.append((str(i),float(off['build_s']),float(off['setup_s']),ms))
assert len(scenes)==30 and len(set(i for i,*_ in four))==len(four)==20
summary=[];pairs=[];detail=[]
fig,axes=plt.subplots(1,3,figsize=(12,4.4),layout='constrained')
for label,batch,flag in [('3R original',scenes,'success'),('3R pre-grid',scenes,'slice_success'),('4R',four,'success')]:
    data=[];times=[[] for _ in methods]
    for scene,build,setup,ms in batch:
        sets=[];block=[]
        for j,k in enumerate(methods):
            m=ms[k]; ts=m['recovery']
            assert m['success'] and len(ts)==(40 if label=='4R' else 30)
            keys={(t['progress_fraction'],t['failed_joint']) for t in ts}
            assert len(keys)==len(ts)
            if j:assert keys==prev
            prev=keys
            tt='total_seconds' if label=='4R' else ('slice_seconds' if flag=='slice_success' else 'total_online_seconds')
            times[j].extend(t[tt]*1000 for t in ts)
            good={}
            for t in ts:
                if not t[flag]:continue
                assert t['success'] and t.get('collision_free',True)
                length=np.linalg.norm(np.diff(t['waypoints'],axis=0),axis=1).sum()
                assert abs(length-t['path_length'])<1e-6
                good[t['progress_fraction'],t['failed_joint']]=length
            sets.append(good)
            block.append([len(good),len(ts),m['path_length'],sum(good.values()),build,setup,m['total_seconds']])
        common=set.intersection(*(set(g) for g in sets))
        for j,g in enumerate(sets):
            block[j].extend([len(common),sum(g[x] for x in common)])
            detail.append(dict(cohort=label,scene=scene,method=f'M{j+1}',success=len(g),locks=len(prev),nominal=block[j][2],successful_sum=sum(g.values()),common=len(common),common_sum=block[j][-1]))
        data.append(block)
    a=np.asarray(data)
    def metrics(x):
        n,t,l,s,b,g,q,h,u=np.moveaxis(x,-1,0)
        return np.stack([100*n/t,l,s/n,u/h],axis=-1)
    raw=metrics(a.mean(axis=0))
    ids=np.random.default_rng(20261221).integers(len(a),size=(20000,len(a)))
    boot=metrics(a[ids].mean(axis=1))
    names=['recovery_pct','nominal_rad','successful_rad','common_rad']
    def intervals(values,samples):
        lo,hi=np.percentile(samples,[2.5,97.5],axis=0)
        return {key+suffix:round(float(arr[k]),6) for k,key in enumerate(names) for suffix,arr in [('',values),('_lo',lo),('_hi',hi)]}
    for j in range(4):
        n,t,l,s,b,g,q,h,u=a[:,j].sum(axis=0)
        summary.append(dict(cohort=label,method=f'M{j+1}',success=int(n),locks=int(t),common=int(h),**intervals(raw[j],boot[:,j]),build_s=b/len(a),setup_s=g/len(a),prepared_s=q/len(a),response_median_ms=np.median(times[j]),response_p95_ms=np.percentile(times[j],95)))
        if j<3:
            v=a[:,3,0]-a[:,j,0]
            pairs.append(dict(cohort=label,pair=f'M4-M{j+1}',win=sum(v>0),tie=sum(v==0),loss=sum(v<0),**intervals(raw[3]-raw[j],boot[:,3]-boot[:,j])))
    if label=='3R original':continue
    for ax,k in zip(axes,[0,1,3]):
        x=np.arange(4)+(-.12 if label!='4R' else .12)
        lo,hi=np.percentile(boot[:,:,k],[2.5,97.5],axis=0)
        ax.errorbar(x,raw[:,k],yerr=[raw[:,k]-lo,hi-raw[:,k]],fmt='o',color='#116b72' if label=='4R' else '#b55a25',capsize=4,label=label)
        ax.set_xticks(range(4),['M1','M2','M3','M4']);ax.set_ylim(bottom=0);ax.grid(axis='y',alpha=.22)
        ax.spines[['top','right']].set_visible(False)
for ax,title in zip(axes,['Recovery (%)','Nominal length (rad)','Common-success length (rad)']):ax.set_title(title)
axes[0].legend(frameon=False)
fig.suptitle('Formal cohorts  •  95% scene bootstrap intervals')
fig.savefig(out/'comparison.png',dpi=180)
table('summary.csv',summary);table('paired.csv',pairs);table('scenes.csv',detail)
