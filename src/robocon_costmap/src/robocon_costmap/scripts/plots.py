"""图上的每个像素对应同一世界坐标，不平滑未知格。"""
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap


def draw(out,a,names,meta,valid):
    plt.rcParams.update({'font.size':10,'text.color':'#233448','axes.labelcolor':'#233448',
                         'axes.edgecolor':'#ccd4da','xtick.color':'#526577','ytick.color':'#526577'})
    x,y = meta['origin']
    w,h = meta['length']
    scores = LinearSegmentedColormap.from_list('score',['#ae3442','#f8c572','#f5f2ca','#68c6ac','#00746f'])
    fig, axes = plt.subplots(4,2,figsize=(15,14))
    fig.subplots_adjust(top=.91,bottom=.05,left=.053,right=.966,wspace=.18,hspace=.35)
    fig.text(.053,.96,'ROBOCON 2027   /   Terrain and traversability',size=22,weight='bold')
    fig.text(.053,.932,'GridMap   •   map frame (m)   /   magenta = unknown   /   scores fixed to 0–1, higher = easier',size=12)
    for k,ax in enumerate(axes.flat):
        i = k//2+4*(k%2)
        z = a[names[i]]
        cmap = (scores if i>=4 else plt.get_cmap('viridis')).copy()
        cmap.set_bad('#e944c5')
        im = ax.imshow(z,origin='lower',extent=(x,x+w,y,y+h),vmin=0,
                       vmax=1 if i>=4 else np.nanmax(z),cmap=cmap,interpolation='nearest')
        ax.set_title(names[i]+(['   (m)','   (m)','   (deg)','   (m)'][i] if i<4 else ''),
                     loc='left',weight='bold',pad=8)
        ax.set_xticks(np.arange(-6,7,2))
        ax.set_yticks([-2,0,2])
        fig.colorbar(im,ax=ax,fraction=.022,pad=.022)
    fig.savefig(out/'layers.png',dpi=175)
    plt.close(fig)
    fig,ax = plt.subplots(figsize=(10,5.3))
    counts,edges,bars = ax.hist(valid,bins=np.linspace(0,1,21),edgecolor='white')
    for b,x0,v in zip(bars,edges,counts):
        b.set_facecolor(scores(x0+.025))
        if v:
            ax.text(x0+.025,v*1.12,str(int(v)),ha='center',size=9)
    ax.set_yscale('log')
    ax.set_ylim(.8,counts.max()*2.8)
    ax.set_xlim(0,1)
    ax.set_xticks(np.arange(11)/10)
    ax.set_xlabel('Traversability   /   higher = easier')
    ax.set_ylabel('Cell count   /   log scale')
    ax.set_title(f'ROBOCON 2027   /   {len(valid):,} valid scores   •   {a[names[-1]].size-len(valid)} unknown excluded',
                 loc='left',weight='bold',pad=15)
    ax.set_axisbelow(True)
    ax.grid(axis='y',alpha=.22)
    fig.tight_layout()
    fig.savefig(out/'histogram.png',dpi=165)
    plt.close(fig)
