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

root = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(root))
from scripts.planar3R_iris_regions import load_iris_checkpoint, interior_point, polytope_adjacency
from scripts.planar3R_post_failure_planner import slice_regions
from scripts.planar3R_collision import link_points

with zipfile.ZipFile(root/'results/planar3r/archives/formal_d12_30.zip') as archive:
    prefix = 'formal_d12_30/circle_direct_1101000/'
    scene = json.loads(archive.read(prefix+'result.json'))
    parents, _ = load_iris_checkpoint(io.BytesIO(archive.read(prefix+'base.npz')))

mpl.rcParams.update({'font.size':8, 'pdf.fonttype':42, 'axes.linewidth':.6})
fig, axes = plt.subplots(1,3,figsize=(7.08,2.69))
fig.subplots_adjust(left=.05,right=.99,top=.84,bottom=.235,wspace=.31)
navy, teal, red = '#203956','#00736c','#b94619'
pale, gray = '#b3e5d9','#d8dfe8'
work = axes[0]
for obstacle in scene['obstacles']:
    work.add_patch(Circle(obstacle['center'],obstacle['radius'],fc='#e8b370',ec='#a75e19'))
work.plot(*scene['goal'],marker='*',ms=10,color=navy)
work.text(*scene['goal'],'  Goal',va='center',color=navy)
work.set(xlim=(-3,3),ylim=(-3,3),xlabel='x (m)',ylabel='y (m)')
work.set_title('(a)  At the lock',fontweight='bold',fontsize=8.5)
for ax, name, label, color in zip(axes[1:],['collision','connected'],['(b)  M3','(c)  M4'],[red,teal]):
    trials = scene['methods'][name]['recovery']
    t, = [r for r in trials if r['failed_joint']==3 and r['progress_fraction']==4/11]
    q = np.array(t['failure_configuration'])
    xy = np.array(link_points(q))
    work.plot(*xy.T,'o-',lw=2,ms=4,color=color,mec='white',mew=.5)
    work.annotate(label[-2:],xy[-1],xytext=((-6,-14) if name=='connected' else (-12,8)),
                  textcoords='offset points',color=color,fontweight='bold')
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
        assert np.allclose(path[:,2],q[2])
        ax.plot(*path[:,:2].T,color=teal,lw=2.1)
    ax.plot(*q[:2],marker='o',color=red,mec='white',ms=6)
    ax.plot(*goals.T,linestyle='none',marker='*',color=navy,ms=9)
    ax.set(xlim=(-np.pi,np.pi),ylim=(-np.pi,np.pi),xlabel=r'$q_1$ (rad)',ylabel=r'$q_2$ (rad)')
    ax.set_title(label+rf'   $q_3={q[2]:.3f}$',fontweight='bold',fontsize=8.5)
for ax in axes:
    ax.set(aspect='equal',xticks=[-2,0,2],yticks=[-2,0,2])
    ax.tick_params(length=2,pad=2)
    for spine in ax.spines.values():
        spine.set_color('#7d8d9c')
fig.legend(handles=[Patch(color=pale,label='Lock component'),Patch(color=gray,label='Other components'),
                    Line2D([],[],marker='o',color=red,ls='',label='Lock state'),
                    Line2D([],[],marker='*',color=navy,ls='',ms=9,label='Safe IK'),
                    Line2D([],[],color=teal,lw=2,label='Recovery')],
           loc='lower center',ncol=5,frameon=False,handlelength=1.4,columnspacing=1.4,fontsize=7.5)
fig.savefig(Path(__file__).parent/'figures/lock_example.pdf',bbox_inches='tight',pad_inches=.035)
