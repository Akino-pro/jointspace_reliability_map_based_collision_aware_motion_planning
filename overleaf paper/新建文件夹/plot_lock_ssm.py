"""Rebuild the illustrative 3R panels from the compact formal archive."""
from pathlib import Path
import io
import json
import sys
import zipfile

import matplotlib as mpl
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Patch
from matplotlib.lines import Line2D
import networkx as nx
import numpy as np
from scipy.spatial import HalfspaceIntersection, ConvexHull

root = Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(root))
from scripts.planar3R_iris_regions import load_iris_checkpoint, interior_point, polytope_adjacency
from scripts.planar3R_post_failure_planner import slice_regions
from scripts.planar3R_collision import link_points, is_collision_free

with zipfile.ZipFile(root/'results/planar3r/archives/formal_d12_30.zip') as archive:
    prefix = 'formal_d12_30/circle_direct_1101000/'
    scene = json.loads(archive.read(prefix+'result.json'))
    parents, _ = load_iris_checkpoint(io.BytesIO(archive.read(prefix+'base.npz')))

mpl.rcParams.update({'font.size':8, 'pdf.fonttype':42, 'axes.linewidth':.6})
fig, axes = plt.subplots(1,3,figsize=(7.08,4.02))
fig.subplots_adjust(left=.05,right=.99,top=.913,bottom=.476,wspace=.32)
navy, teal = '#203956','#00736c'
pale, gray = '#b3e5d9','#d8dfe8'
work = axes[0]
# Analytic goal SSM for the archived unit-link planar arm.
x,y=scene['goal']
radius=np.hypot(x,y)
limit=2*np.arccos((radius-1)/2)
def branch(c,sign):
    length=2*np.cos(c/2)
    a=sign*np.arccos(np.clip((radius**2-1-length**2)/(2*length),-1,1))
    return np.stack([np.arctan2(y,x)-np.arctan2(length*np.sin(a),1+length*np.cos(a)),a-c/2,c],axis=-1)
u=limit*np.sin(np.linspace(-np.pi/2,np.pi/2,801))
curve=np.vstack([branch(u,1),branch(u[::-1],-1)])
assert np.allclose(np.exp(1j*np.cumsum(curve,axis=1)).sum(axis=1),x+1j*y)
def project(points):
    return (np.asarray(points)-[.75,0,0]) @ np.array([[.84,.23],[-.54,.36],[0,.9]])
def inset(ax,t,q):
    box=ax.get_position()
    a=fig.add_axes([box.x0-.014,.006,box.width+.028,.407])
    a.set(aspect='equal',xlim=(-3.45,3.45),ylim=(-2.95,2.95))
    a.axis('off')
    c=q[2]
    assert t['link_lengths']==[1,1,1]
    assert np.allclose([branch(c,1),branch(c,-1)],t['ik_solutions'])
    corners=np.array([[-1,-2.45,c],[2.5,-2.45,c],[2.5,2.45,c],[-1,2.45,c]])
    a.fill(*project(corners).T,fc='#88bdec',ec='#347bb1',alpha=.49,lw=.85,zorder=2)
    # Split at the exact IK intersections and keep each arc continuous.
    lower=np.r_[c,u[u<c][::-1]]
    upper=np.r_[c,u[u>c]]
    for angles,style in [(lower,(0,(2.6,1.7))),(upper,'-')]:
        arc=np.vstack([branch(angles,1),branch(angles[::-1],-1)])
        a.plot(*project(arc).T,color='black',lw=1.35,ls=style,zorder=3)
    origin=np.array([-1.65,1.23,1.22])
    for j,offset in enumerate([(4,0),(-5,0),(0,4)]):
        end=project(origin+np.eye(3)[j]*.86)
        a.annotate('',xy=end,xytext=project(origin),arrowprops=dict(arrowstyle='->',lw=.65,shrinkA=0,shrinkB=0,mutation_scale=6))
        a.annotate('$q_'+str(j+1)+'$',end,xytext=offset,textcoords='offset points',fontsize=7,ha='center',va='center')
    for g in t['ik_solutions']:
        safe=any(np.allclose(g,h) for h in t['collision_free_ik_solutions'])
        target=t['slice_success'] and np.allclose(g,t['waypoints'][-1])
        for panel,xy in [(ax,g[:2]),(a,project(g))]:
            if target:
                panel.plot(*xy,'o',ms=12,mfc='white',mec=teal,mew=1.3,zorder=5)
            panel.plot(*xy,marker='*' if safe else 'X',ms=10 if safe else 7,color=navy if safe else '#be3829',mec='white',mew=.5,zorder=6)

def draw_direct_checks(ax,t,q):
    # These straight interpolations illustrate collisions, not planner outputs.
    for number,goal in enumerate(t['ik_solutions'],1):
        samples=np.linspace(q,goal,10001)
        hits=np.array([not is_collision_free(x,t['obstacles'],t['link_lengths'],
                                            t['link_radius']) for x in samples])
        assert hits.any() and not hits[0]
        first=np.flatnonzero(hits)[0]
        lo,hi=samples[first-1],samples[first]
        for _ in range(36):
            mid=(lo+hi)/2
            if is_collision_free(mid,t['obstacles'],t['link_lengths'],t['link_radius']):
                lo=mid
            else:
                hi=mid
        arm=np.array(link_points(hi,t['link_lengths']))
        print('M3 contact',number,np.round(hi,7))
        work.plot(*arm.T,color='#c22e21',ls=(0,(3,1.6)),lw=1.45,marker='o',
                  ms=3.1,mec='white',mew=.35,zorder=5)
        style=dict(color='#b5261b',fontsize=7.8,fontweight='bold',ha='center',va='center',
                   textcoords='offset points',zorder=9)
        work.annotate(str(number),arm[-1],xytext=(6,0),**style)
        ax.annotate(str(number),hi[:2],xytext=((-14,4) if number==1 else (3,-14)),**style)
        ax.plot(*samples[:, :2].T,ls=(0,(3,2)),lw=1.15,color='#465771',zorder=3)
        for i,j in np.flatnonzero(np.diff(np.r_[False,hits,False])).reshape(-1,2):
            segment=samples[i:j,:2]
            ax.plot(*segment.T,color='#c22e21',lw=2.6,zorder=4)
            center=segment.mean(axis=0)
            ax.add_patch(Circle(center,.39 if j==len(samples) else .36,
                                fill=False,ec='#c22e21',lw=1.15,zorder=7))

for obstacle in scene['obstacles']:
    work.add_patch(Circle(obstacle['center'],obstacle['radius'],fc='#ffbe54',ec='#985100',lw=.9,zorder=4))
    work.annotate('Obstacle',obstacle['center'],xytext=(-.43,1.45),
                  color='#814200',va='center',arrowprops=dict(arrowstyle='->',lw=.9,
                  color='#985100',shrinkB=6),zorder=8)
work.plot(*scene['goal'],marker='*',ms=9,color=navy,mec='white',mew=.45,zorder=8)
work.annotate('Goal',scene['goal'],xytext=(0,6),textcoords='offset points',ha='center',color=navy)
work.set(xlim=(-.55,2.55),ylim=(-1.12,1.98),xlabel='x (m)',ylabel='y (m)')
work.set_title('(a)  Workspace',fontweight='bold',fontsize=8.5)
for ax, name, label in zip(axes[1:],['collision','connected'],['(b)  M3','(c)  M4']):
    trials = scene['methods'][name]['recovery']
    t, = [r for r in trials if r['failed_joint']==3 and r['progress_fraction']==4/11]
    q = np.array(t['failure_configuration'])
    regions = slice_regions(parents,3,q[2])
    graph = nx.Graph()
    graph.add_nodes_from(range(len(regions)))
    graph.add_edges_from(polytope_adjacency(regions))
    start = next(i for i,p in enumerate(regions) if p.contains(q[:2]))
    connected = nx.node_connected_component(graph,start)
    goals = np.array(t['collision_free_ik_solutions'])[:,:2]
    assert all(any(r.contains(g) for r in regions) for g in goals)
    assert any(regions[i].contains(g) for i in connected for g in goals)==t['slice_success']
    for i,p in enumerate(regions):
        rows = np.linalg.norm(p.A,axis=1)>1e-12
        A,b = p.A[rows],p.b[rows]
        pts = HalfspaceIntersection(np.c_[A,-b],interior_point(A,b)).intersections
        ax.fill(*pts[ConvexHull(pts).vertices].T,fc=pale if i in connected else gray,ec='none')
    if t['slice_success']:
        path = np.array(t['waypoints'])
        arm=np.array(link_points(path[-1],t['link_lengths']))
        assert np.allclose(arm[-1],scene['goal'],atol=1e-5)
        assert is_collision_free(path[-1],t['obstacles'],t['link_lengths'],t['link_radius'])
        work.plot(*arm.T,'o-',lw=2,color='#00854f',ms=3.6,mec='white',mew=.4,zorder=3)
        assert np.allclose(path[:,2],q[2])
        ax.plot(*path[:,:2].T,color=teal,lw=2.1)
    if name=='collision':
        draw_direct_checks(ax,t,q)
    ax.plot(*q[:2],zorder=5,marker='o',color='#e67521',mec='white',ms=6)
    inset(ax,t,q)
    ax.set(xlim=(-np.pi,np.pi),ylim=(-np.pi,np.pi),xlabel=r'$q_1$ (rad)',ylabel=r'$q_2$ (rad)')
    ax.set_title(label+rf'   $q_3={q[2]:.3f}$ rad',fontweight='bold',fontsize=8.5)
for ax in axes:
    ax.set(aspect='equal',xticks=[-2,0,2],yticks=[-2,0,2])
    ax.tick_params(length=2,pad=2)
    for spine in ax.spines.values():
        spine.set_color('#7d8d9c')
work.set(xticks=[0,1,2],yticks=[-1,0,1],xlim=(-.55,2.55),ylim=(-1.12,1.98))
work.plot(0,0,'o',color=navy,ms=4,zorder=9)
work.legend(handles=[Line2D([],[],ls='--',color='#c22e21',label='First contact'),
                     Line2D([],[],color='#00854f',lw=2,label='M4 goal')],
            loc='lower left',frameon=False,fontsize=7.2,labelspacing=.22,borderpad=.12,handlelength=1.7)
def mark(marker,color,label,size=7):
    return Line2D([],[],marker=marker,color=color,ls='none',ms=size,label=label)
fig.legend(handles=[Line2D([],[],color='black',lw=1.35,label='Goal SSM'),
    Patch(fc='#c3def6',ec='#659aca',label='Lock plane'),
    Patch(color=pale,label='Component at lock'),Patch(color=gray,label='Other components'),
    mark('o','#e67521','Lock state',6),mark('X','#be3829','Colliding IK'),
    mark('*',navy,'Collision-free IK',10),
    Line2D([],[],color='#465771',lw=1.15,ls='--',label='Direct path to IK'),
    Line2D([],[],color='#c22e21',lw=2,marker='o',mfc='none',mec='#c22e21',ms=9,label='Collision along path'),
    Line2D([],[],color=teal,lw=2,marker='o',mfc='white',mec=teal,label='Recovery to selected IK')],
    loc='center left',bbox_to_anchor=(.043,.206),frameon=False,handlelength=1.7,labelspacing=.17,fontsize=7.8)
fig.savefig(Path(__file__).parent/'figure/lock_example.png',dpi=600,bbox_inches='tight',pad_inches=.045)

