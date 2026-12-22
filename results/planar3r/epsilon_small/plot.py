"""Plot the complete matched sensitivity study."""
from pathlib import Path
import csv
import numpy as np
import matplotlib.pyplot as plt
root=Path(__file__).resolve().parent
rows=list(csv.DictReader((root/'summary.csv').open()))
assert len(rows)==5 and all(int(r['matched_tasks'])==30 for r in rows)
def col(key):return np.array([float(r[key]) for r in rows])
x=np.arange(5)
fig,axes=plt.subplots(1,3,figsize=(12.0,4.25))
fig.subplots_adjust(top=.74,left=.065,right=.98,bottom=.235,wspace=.32)
for j,(ax,title,a,b) in enumerate(zip(axes,['Recovery rate (%)','Mean nominal length (rad)','Recovery gain vs 0.01 (pp)'],
        [col('pct'),col('nominal_rad'),col('gain_pp')],
        [100*col('pool_recovered')/col('locks'),col('pool_rad'),None])):
    ax.set_title(title,loc='left',fontsize=11,weight='bold',color='#20364b',pad=12)
    ax.set_xticks(x,[r'$10^{-%d}$'%i for i in range(2,7)])
    ax.set_xlim(-.36,4.36)
    ax.set_xlabel('Reliability offset ε',fontsize=9)
    ax.grid(axis='y',color='#dee6eb',lw=.8)
    ax.spines[['right','top','left']].set_visible(False)
    ax.spines['bottom'].set_color('#a6b3bb')
    ax.tick_params(length=0,pad=6,labelsize=9)
    ax.set_axisbelow(True)
    if b is not None:
        ax.plot(x,a,'o-',c='#146765',lw=2,label='Native search')
        ax.plot(x,b,'s--',c='#b45b24',lw=1.6,ms=5,label='Same candidate pool')
        ax.margins(y=.17)
    else:
        ax.axhline(0,color='#738092',lw=1)
        ax.errorbar(x[1:],a[1:],yerr=[(a-col('low_pp'))[1:],(col('high_pp')-a)[1:]],
                    fmt='o',color='#146765',capsize=4)
        ax.plot(0,0,'o',mfc='white',mec='#146765')
fig.text(.028,.914,'Planar 3R   /   Small ε sensitivity',weight='bold',fontsize=16,color='#20364b')
fig.legend(*axes[0].get_legend_handles_labels(),ncol=2,loc='upper right',bbox_to_anchor=(.985,.995),frameon=False)
fig.text(.028,.045,'30 shared scenes  •  900 locks per offset  •  IRIS-only recovery  •  Intervals use paired scene resampling (95%). Pool selection is diagnostic.',fontsize=9,color='#42576a')
fig.savefig(root/'sensitivity.pdf',metadata={'CreationDate':None})
fig.savefig(root/'sensitivity.png',dpi=170)
