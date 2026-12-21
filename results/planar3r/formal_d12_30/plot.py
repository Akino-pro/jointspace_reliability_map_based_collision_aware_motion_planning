"""Plot separate offline and online benchmarks from validated aggregates."""
import json
from pathlib import Path
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

root = Path(__file__).parent
offline = json.loads((root/"offline_summary.json").read_text())["0"]
online = json.loads((root/"summary.json").read_text())["methods"]
plt.rcParams.update({"font.size":10, "text.color":"#132d44", "svg.fonttype":"none",
                     "axes.spines.top":False,"axes.spines.left":False,
                     "axes.spines.right":False,"axes.spines.bottom":False})
fig,axes = plt.subplots(1,2,figsize=(11.5,4.15))
fig.subplots_adjust(left=.06,right=.98,bottom=.23,top=.75,wspace=.26)
for i,ax in enumerate(axes):
    ax.set_xlim(0,106)
    ax.set_ylim(3.5,-.5)
    ax.set_axisbelow(True)
    ax.set_xticks(range(0,101,25),[f"{x}%" for x in range(0,101,25)])
    ax.grid(axis="x",color="#dae3e9")
    ax.tick_params(length=0,labelcolor="#345264")
    ax.set_yticks(range(4),["M1","M2","M3","M4"])
    ax.text(0,1.24,["Offline  /  Map agreement","Online  /  Recovery success"][i],
            fontsize=15,weight="bold",transform=ax.transAxes)
    ax.text(0,1.09,["5,760 covered locks compared with grid search",
                     "900 simulated failures per method on planned paths"][i],
            color="#466179",transform=ax.transAxes)
    for j,k in enumerate(("length","kinematic","collision","connected")):
        if not i and not j:
            ax.text(1,j,"Length baseline has no predictor",va="center",color="#60778b")
            continue
        b=online[k]["baseline"]
        x=100*b["slice"]/b["trials"] if i else 100*offline[k]["accuracy"]
        total=100*b["total"]/b["trials"] if i else x
        ax.barh(j,x,height=.54,color=["#547997","#097a77"][i])
        if i:
            ax.barh(j,total-x,left=x,height=.54,color="#efad47")
        ax.text(total+1,j,f"{total:.1f}%",va="center",weight="bold")
fig.text(.06,.065,"M1  Length     M2  Kinematic     M3  Collision     M4  Connected")
fig.text(.56,.065,"■  Slice recovery",color="#097a77")
fig.text(.73,.065,"■  Additional grid rescues",color="#a45c00")
fig.savefig(root/"offline_online.svg")
fig.savefig(root/"offline_online.png",dpi=160)
