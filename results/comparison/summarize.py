"""Rebuild tables and figure from frozen formal archives, without changing any plans."""
from pathlib import Path
import json,csv,hashlib,zipfile
import numpy as np
import matplotlib.pyplot as plt
out=Path(__file__).resolve().parent
base=out.parent
methods=['length','kinematic','collision','connected']
def read(p):return json.loads(p.read_text())

def verified_archive(family, batch):
    folder=base/family/'archives'
    path=folder/(batch+'.zip')
    expected=read(folder/'index.json')[batch]['sha256']
    if hashlib.sha256(path.read_bytes()).hexdigest()!=expected:
        raise ValueError(f'Corrupt archive {path}')
    return zipfile.ZipFile(path)

def rows(p):
    with p.open() as f:return list(csv.DictReader(f))
def table(name,data):
    with (out/name).open('w') as f:
        w=csv.DictWriter(f,fieldnames=data[0],lineterminator='\n')
        w.writeheader();w.writerows(data)
p=base/'planar3r/formal_d12_30'
scenes=[]
with verified_archive('planar3r',p.name) as archive:
    for r in rows(p/'offline.csv'):
        d=json.loads(archive.read(f"{p.name}/{r['scene']}/result.json"))
        assert d['complete'] and all(m['collision_free'] and m['cost_valid'] and m['reliability_epsilon']==.01 for m in d['methods'].values())
        scenes.append((r['scene'],float(r['audited_cover_s']),d['shared_setup_seconds'],d['methods']))
four=[]
for batch in ['equal_formal','equal_formal_b']:
    root=base/'spatial4r'/batch
    with verified_archive('spatial4r',batch) as archive:
        for i in read(root/'decision.json')['eligible']:
            prefix=f"{batch}/expanded/{i}/"
            off,=rows(root/f'offline{i}.csv')
            d=json.loads(archive.read(prefix+'online.json'))
            raw_plan=archive.read(prefix+'nominal.json')
            assert not d['direct_fallback'] and d['source']==hashlib.sha256(raw_plan).hexdigest()
            nominal=json.loads(raw_plan)
            assert nominal['failure_probabilities']==[.25]*4 and nominal['epsilon']==.01
            ms={}
            for r in rows(root/f'result{i}.csv'):
                ts=[dict(x['trial'],progress_fraction=x['position']) for x in d['rows'] if x['method']==r['method']]
                assert sum(t['success'] for t in ts)==int(r['success']) and r['planned']=='True'
                plan=nominal['methods'][r['method']]
                assert plan['success'] and plan['collision_free'] and plan['cost_valid']
                ms[r['method']]=dict(success=True,waypoints=plan['waypoints'],path_length=float(r['length']),total_seconds=float(r['query_s']),recovery=ts)
            four.append((str(i),float(off['build_s']),float(off['setup_s']),ms))
assert len(scenes)==30 and len(set(i for i,*_ in four))==len(four)==20
# Read the synced archive directly so a stale unpacked run cannot change the cohort.
seven=[]
root=base/'spatial7r/equal_formal20'
assert hashlib.sha256((root/'records.zip').read_bytes()).hexdigest()==(root/'records.sha256').read_text().split()[0]
accepted=[r['scene'] for r in rows(root/'intake.csv') if r['status']=='complete']
assert len(set(accepted))==len(accepted)==20
available={k:[] for k in methods}
with zipfile.ZipFile(root/'records.zip') as archive:
    for scene in accepted:
        def raw(name):return archive.read(f'{scene}/{name}')
        cfg=json.loads(raw('protocol.json'))
        assert cfg['lock_probabilities']==[1/7]*7 and cfg['epsilon']==.01
        replay=json.loads(raw('recovery.json'))
        assert all(hashlib.sha256(raw(name)).hexdigest()==h for name,h in replay['sources'].items())
        nom=json.loads(raw('nominal.json'))
        g=json.loads(raw('geometry.json'))
        assert g['graph']==nom['graph']
        initial=json.loads(archive.read(f'base/{scene}/check.json'))
        timing={stage:float(t) for stage,t,rc in csv.reader(raw('timing.csv').decode().splitlines()) if rc=='0'}
        build=initial['build_s']+initial['validation_s']+timing['grow']
        ms={}
        for k in methods:
            plan=nom['methods'][k]
            ts=[dict(t,progress_fraction=t['index']/11,failed_joint=t['joint'],
                     path_length=t['length'],total_seconds=t['seconds'])
                for t in replay['rows'] if t['method']==k]
            if not plan['success']:
                assert not ts
                continue
            assert plan['collision_free'] and plan['cost_valid'] and plan['hull_targets_sha256']==g['hulls']
            assert len(ts)==70
            available[k].extend(ts)
            ms[k]=dict(plan,path_length=plan['length'],total_seconds=plan['query_s'],recovery=ts)
        if len(ms)==4:
            seven.append((scene,build,g['setup_s']+g['pruning_s'],ms))
assert len(seven)==19
for k,counts in zip(methods,rows(root/'balanced.csv')):
    assert counts['method']==k and int(counts['scenes'])==len(seven)
    a=read(root/'aggregate.json')['methods'][k]
    assert len(available[k])==a['locks'] and sum(t['success'] for t in available[k])==a['successes']
summary=[];pairs=[];detail=[];joints=[];timing_rows=[]
for label,batch,flag,dof in [('3R original',scenes,'success',3),('3R pre-grid',scenes,'slice_success',3),
                             ('4R',four,'success',4),('7R',seven,'success',7)]:
    data=[];times=[[] for _ in methods]
    matched=[[] for _ in methods]
    joint_counts=np.zeros((4,dof),dtype=int)
    for scene,build,setup,ms in batch:
        sets=[];block=[]
        for j,k in enumerate(methods):
            m=ms[k]; ts=m['recovery']
            assert m['success'] and len(ts)==10*dof
            assert abs(np.linalg.norm(np.diff(m['waypoints'],axis=0),axis=1).sum()-m['path_length'])<1e-6
            keys={(t['progress_fraction'],t['failed_joint']) for t in ts}
            assert keys=={(i/11,k) for i in range(1,11) for k in range(1,dof+1)}
            if j:assert keys==prev
            prev=keys
            tt='total_seconds' if dof!=3 else ('slice_seconds' if flag=='slice_success' else 'total_online_seconds')
            times[j].extend(t[tt]*1000 for t in ts)
            good={}
            for t in ts:
                if not t[flag]:continue
                joint_counts[j,t['failed_joint']-1]+=1
                assert t['success'] and t.get('collision_free',True)
                length=np.linalg.norm(np.diff(t['waypoints'],axis=0),axis=1).sum()
                assert abs(length-t['path_length'])<1e-6
                good[t['progress_fraction'],t['failed_joint']]=length
            sets.append(good)
            block.append([len(good),len(ts),m['path_length'],sum(good.values()),build,setup,m['total_seconds']])
        common=set.intersection(*(set(g) for g in sets))
        for j,g in enumerate(sets):
            matched[j].extend(g[x] for x in common)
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
        summary[-1].update(tasks=len(batch),nominal_median_rad=np.median(a[:,j,2]),common_median_rad=np.median(matched[j]))
        if label!='3R original':
            timing_rows.append(dict(cohort=label,method=f'M{j+1}',tasks=len(batch),offline_cover_s=b/len(a),
                task_setup_s=g/len(a),prepared_query_s=q/len(a),prepared_median_s=np.median(a[:,j,6]),
                response_median_ms=np.median(times[j]),response_p95_ms=np.percentile(times[j],95)))
            for idx,count in enumerate(joint_counts[j]):
                joints.append(dict(cohort=label,method=f'M{j+1}',joint=idx+1,success=count,locks=len(batch)*10,
                                   M4_minus_method=joint_counts[3,idx]-count))
        if j<3:
            v=a[:,3,0]-a[:,j,0]
            pairs.append(dict(cohort=label,pair=f'M4-M{j+1}',win=sum(v>0),tie=sum(v==0),loss=sum(v<0),**intervals(raw[3]-raw[j],boot[:,3]-boot[:,j])))
            for k in (1,3):
                key=names[k]+'_change_pct'
                samples=100*(boot[:,3,k]/boot[:,j,k]-1)
                lo,hi=np.percentile(samples,[2.5,97.5])
                pairs[-1].update({key:100*(raw[3,k]/raw[j,k]-1),key+'_lo':lo,key+'_hi':hi})
for item,expected in zip(summary[-4:],rows(root/'balanced.csv')):
    assert item['method']=='M'+str(methods.index(expected['method'])+1)
    assert item['success']==int(expected['successes']) and item['common']==int(expected['matched_locks'])
    for key,field in [('nominal_rad','nominal_mean_rad'),('common_rad','matched_mean_rad'),('prepared_s','query_mean_s')]:
        assert abs(item[key]-float(expected[field]))<1e-6
table('summary.csv',summary);table('paired.csv',pairs);table('scenes.csv',detail)
table('timing.csv',timing_rows);table('joints.csv',joints)

# Report relative changes separately from absolute length differences.
main=[r for r in pairs if r['cohort']!='3R original']
primary=[r for r in summary if r['cohort']!='3R original']
lengths=[]
for r in main:
    cohort=r['cohort']
    comparator=r['pair'][-2:]
    selected=[s for s in detail if s['cohort']==cohort]
    def by_scene(method):
        return {s['scene']:s['nominal'] for s in selected if s['method']==method}
    m4,ref=by_scene('M4'),by_scene(comparator)
    assert m4.keys()==ref.keys()
    for scene in m4:
        lengths.append(dict(cohort=cohort,scene=scene,pair=r['pair'],nominal_change_pct=100*(m4[scene]/ref[scene]-1)))
table('length_by_scene.csv',lengths)

plt.rcParams.update({'font.size':10,'pdf.fonttype':42,'axes.spines.top':False,
                     'axes.spines.right':False,'axes.spines.left':False})
fig,axes=plt.subplots(1,3,figsize=(12.6,5.15))
fig.subplots_adjust(left=.132,right=.977,top=.794,bottom=.18,wspace=.21)
fig.text(.024,.929,'M4 compared with each baseline',fontsize=17,weight='bold',color='#172e46')
fig.text(.024,.869,'IRIS-only recovery    /    30 planar 3R, 20 spatial 4R and 19 spatial 7R tasks',color='#475668',fontsize=11)
ys=[9.4,8.4,7.4,5.8,4.8,3.8,2.2,1.2,.2]
colors=['#106860','#a25317','#3e559c']
panels=[('recovery_pct','Recovery gain','percentage points',(-1,47),[0,10,20,30,40]),
        ('nominal_rad_change_pct','Nominal length','change in mean (%)',(-25,93),[-20,0,20,40,60,80]),
        ('common_rad_change_pct','Matched recovery length','change in mean (%)',(-20,39),[-20,-10,0,10,20,30])]
for col,(ax,(key,title,units,bounds,ticks)) in enumerate(zip(axes,panels)):
    ax.set(xlim=bounds,ylim=(-.48,10.15),xticks=ticks,yticks=[])
    ax.set_title(title,loc='left',fontsize=11,weight='bold',color='#172e46',pad=8)
    ax.set_xlabel(units,fontsize=9,color='#475668')
    ax.spines['bottom'].set_color('#b3bec7')
    ax.tick_params(axis='x',length=3,labelsize=9,colors='#475668')
    ax.grid(axis='x',color='#e1e7ec',linewidth=.65)
    ax.axvline(0,color='#788694',linewidth=1)
    for y in [6.6,3]:ax.axhline(y,color='#d7dfe6',lw=.85)
    for i,(r,y) in enumerate(zip(main,ys)):
        color=colors[i//3]
        if col==0:
            ax.text(-.052,y,'vs '+r['pair'][-2:],ha='right',va='center',transform=ax.get_yaxis_transform(),fontsize=9)
            if i%3==1:
                ax.text(-.284,y,r['cohort'][:2],transform=ax.get_yaxis_transform(),color=color,
                        weight='bold',va='center',ha='center',fontsize=12)
        value,lo,hi=[r[key+suffix] for suffix in ('','_lo','_hi')]
        ax.hlines(y,lo,hi,color=color,linewidth=1.6)
        ax.plot(value,y,'o',color=color,markersize=6.5,markeredgewidth=.8,markeredgecolor='white')
        ax.text(hi+.024*(bounds[1]-bounds[0]),y,f'{value:+.1f}',va='center',fontsize=9,color=color,weight='bold')
fig.text(.024,.037,'Bars show 95% paired scene bootstrap intervals. Positive length changes indicate longer paths. Matched lengths use only shared successes.',fontsize=9,color='#475668')
for ext in ['png','pdf']:
    metadata={'CreationDate':None} if ext=='pdf' else {}
    fig.savefig(out/f'comparison.{ext}',dpi=180,metadata=metadata)
plt.close(fig)
