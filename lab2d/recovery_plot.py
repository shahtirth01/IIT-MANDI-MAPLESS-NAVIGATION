"""Map a simulated trap recovery and the state changes along it."""
from long_run import scene,OUT,np
import csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.lines import Line2D

colors = dict(TRACK_GOAL='#137e73',AVOID_SUBGOAL='#538ad6',WALL_FOLLOW='#7050c2',
              BACKTRACK='#d15722',SAFE_STOP='#a63143')
fig,axes=plt.subplots(2,1,figsize=(11,6.6))
for ax,profile,title in zip(axes,['full','blind'],
    ['Full rear coverage','Rear gap during approach']):
    rows=list(csv.DictReader(open(OUT/f'fsm-pocket-7-7-{profile}.csv')))
    boxes,goal=scene('pocket',7,7)
    for a,b,c,d in boxes:
        ax.add_patch(Rectangle((a,b),c-a,d-b,color='#c4cfdb'))
    pts=np.array([[float(r['x']),float(r['y'])] for r in rows])
    modes=np.array([r['mode'] for r in rows])
    changes=np.r_[0,np.where(modes[1:]!=modes[:-1])[0]+1,len(rows)]
    for i,j in zip(changes[:-1],changes[1:]):
        mode=modes[i]
        sub=pts[i:j+1]
        ax.plot(*sub.T,color=colors[mode],lw=3 if mode!='BACKTRACK' else 5)
        if len(sub)>20:
            m=len(sub)//2
            ax.annotate('',xy=sub[m+9],xytext=sub[m-9],
                        arrowprops=dict(arrowstyle='-|>',lw=2,color=colors[mode],mutation_scale=15))
    ax.scatter(*pts[0],s=52,c='#1d3346',zorder=5)
    ax.scatter(*pts[-1],s=80,marker='X',c='#a63143' if profile=='blind' else '#137e73',zorder=5)
    ax.set_title(title+'   /   '+rows[-1]['state'].replace('_',' ')+'   /   '+str(round((len(rows)-1)/10,1))+' s',loc='left',weight='bold')
    ax.set_xlim(-.38,7.45)
    ax.set_ylim(-1.24,1.24)
    ax.set_aspect('equal')
    ax.spines[:].set_visible(False)
    ax.set_facecolor('#f3f7fb')
    ax.set_ylabel('y (m)')
axes[-1].set_xlabel('x (m)')
fig.suptitle('7 m goal   /   Same U-shaped trap, different rear visibility',weight='bold',fontsize=16)
fig.legend(handles=[Line2D([0],[0],color=c,lw=4,label=k.lower().replace('_',' ')) for k,c in colors.items()],
           ncol=5,loc='lower center',frameon=False)
fig.subplots_adjust(top=.85,bottom=.15,hspace=.52)
fig.savefig(OUT/'recovery.png',dpi=150,bbox_inches='tight')
