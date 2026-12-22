"""Plot the four observed coverage fractions without treating locks as independent scenes."""
from pathlib import Path
import csv
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

root=Path(__file__).resolve().parent
def read(file):
    with (root/file).open() as f:return list(csv.DictReader(f))
data=read('retry_methods.csv')
graphs=read('retry_graph.csv')
assert len(graphs)==4 and len(data)==16
coverage=np.array([float(r['coverage_pct']) for r in graphs])
fig,axes=plt.subplots(1,3,figsize=(12,4.6))
fig.subplots_adjust(left=.06,right=.987,top=.75,bottom=.23,wspace=.27)
colors=['#545f70','#b86016','#8161b1','#006e66']
styles=['o','s','x','D']
for ax,key,title in zip(axes,['pct','nominal_rad','common_rad'],['Recovery rate (%)','Nominal path (rad)','Recovery on common successes (rad)']):
    for i in range(4):
        yy=[float(r[key]) for r in data if r['method']=='M'+str(i+1)]
        ax.plot(coverage,yy,color=colors[i],marker=styles[i],label='M'+str(i+1),ms=8 if i==1 else 6,
                lw=1.8 if i==3 else 1.2,ls='--' if i==2 else '-',mfc='white' if i==1 else colors[i])
    ax.set_title(title,fontsize=11,pad=12)
    ax.set_xticks(coverage,[f'{v:.1f}' for v in coverage])
    ax.set_xlabel('Safe goal samples covered (%)',labelpad=7,fontsize=10)
    ax.grid(axis='y',alpha=.25)
    ax.spines[['top','right']].set_visible(False)
    ax.set_ylim(bottom=0)
axes[0].set_ylim(0,100)
fig.suptitle('Equal-link 7R   /   One task, four covers, numerical retry on failure',fontsize=15,y=.98)
fig.legend(*axes[0].get_legend_handles_labels(),loc='upper center',ncol=4,frameon=False,bbox_to_anchor=(.5,.92))
fig.text(.5,.042,'70 locks per method and cover. Shared successes at each coverage level: '+
         ', '.join(r['common_n'] for r in data if r['method']=='M4')+'.  Positions are matched by arc fraction and joint.',ha='center',fontsize=9)
fig.savefig(root/'coverage.png',dpi=180)
fig.savefig(root/'coverage.pdf')
