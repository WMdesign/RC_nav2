"""从实收 CSV 绘图，实线叠加独立 R06 碰撞记录。"""
from pathlib import Path
import sys
import numpy as np
import yaml
import matplotlib
matplotlib.use('Agg')
from matplotlib import pyplot as plt, font_manager as fm
from matplotlib.colors import LinearSegmentedColormap, ListedColormap
from matplotlib.patches import Rectangle, Circle, Patch

pkg = Path(__file__).resolve().parents[1]
out = Path(sys.argv[1])
meta = yaml.safe_load((pkg/'maps/elevation.yaml').read_text())
data = np.genfromtxt(out/'cells_r07.csv',delimiter=',',names=True).reshape(meta['height'],meta['width'])
x,y = meta['origin']
dx,dy = meta['length']
bounds = (x,x+dx,y,y+dy)
font = Path('/mnt/c/Windows/Fonts/msyh.ttc')
family = 'Noto Sans CJK SC'
if font.is_file():
    fm.fontManager.addfont(str(font))
    family = fm.FontProperties(fname=str(font)).get_name()
plt.rcParams.update({'font.family':family,'axes.unicode_minus':False,'font.size':10,
                     'text.color':'#172e44','axes.labelcolor':'#375168',
                     'axes.edgecolor':'#a5b5c4','xtick.color':'#506477','ytick.color':'#506477'})
base,orange,red,unknown = '#eff4f7','#ff9f24','#c81d4e','#919eae'
cmap = LinearSegmentedColormap.from_list('cost',[base,'#7ccfc7','#22848c','#184371','#1a1848'],253)
colors = ListedColormap(list(cmap(np.linspace(0,1,253)))+[orange,red,unknown])
fig = plt.figure(figsize=(16,13),facecolor='white')
fig.text(.057,.953,'ROBOCON 2027    /    R07 场地回放',fontsize=22,weight='bold')
fig.text(.058,.923,'map 坐标系    ·    单位 m    ·    265 × 102 格    ·    格距 0.05 m    ·    软半径 0.30 m    ·    衰减系数 6 /m    ·    仿真内切半径 0.070 m',fontsize=12)
fig.legend(handles=[Patch(color=c,label=t) for c,t in [(orange,'253  内切区'),(red,'254  实体格'),(unknown,'255  未知')]],
           loc='upper right',bbox_to_anchor=(.961,.979),frameon=False,ncol=3,fontsize=11)
T,S,M,H,C = [data[k] for k in ('terrain_cost','soft_inflation','obstacle_mask','hard_inflation','global_costmap')]
locs=[(.057,.642),(.539,.642),(.057,.347),(.539,.347),(.057,.052)]
def draw(ax,v,title,palette=colors,maximum=255):
    ax.imshow(v,origin='lower',extent=bounds,interpolation='nearest',cmap=palette,vmin=0,vmax=maximum)
    ax.set_title(title,loc='left',pad=9,fontsize=13,weight='bold')
    ax.tick_params(length=2,pad=4,labelsize=9)

for (left,bottom),key,name in zip(locs,['terrain_cost','soft_inflation','obstacle_mask','hard_inflation','global_costmap'],
    [f'01    R06 原始地形   /   {np.sum((T>0)&(T<=252)):,} 个非零已知源',f'02    软膨胀   /   {np.sum(S>T):,} 格代价上升',
     f'03    实体掩膜   /   红色为 {np.sum(M==1)} 个种子格',f'04    硬层   /   {np.sum(H==253)} 个内切格和 {np.sum(H==254)} 个实体格',
     f'05    R07 融合   /   保留 {np.sum(C==255)} 个未知格']):
    ax=fig.add_axes([left,bottom,.413,.235])
    if key=='obstacle_mask':
        draw(ax,data[key],name,ListedColormap([base,red]),1)
    else:
        draw(ax,data[key],name)
    ax.set_xticks(np.arange(-6,7,2))
    ax.set_yticks([-2,-1,0,1,2])
    ax.set_ylabel('Y (m)')
    ax.set_xlabel('X (m)',labelpad=0)
    if key=='global_costmap':
        for X,Y,W,H in [(.34,-2.59,1.32,1.24),(1.4,1.28,1.2,1.2)]:
            ax.add_patch(Rectangle((X,Y),W,H,edgecolor='#355168',lw=1.1,ls='--',fill=False))
bar=fig.add_axes([.714,.895,.235,.009])
fig.colorbar(plt.cm.ScalarMappable(norm=plt.Normalize(0,252),cmap=cmap),cax=bar,
             orientation='horizontal',ticks=[0,63,126,189,252])
bar.tick_params(labelsize=9,length=2)
fig.text(.541,.894,'已知代价色标   /   01、02、05',fontsize=11)
for left,title,lim in [(.535,'四柱   /   X 向净余 0.70 m',(.36,1.64,-2.60,-1.32)),
                       (.766,'高墙   /   无硬区',(1.40,2.60,1.30,2.50))]:
    ax=fig.add_axes([left,.054,.187,.231])
    draw(ax,data['global_costmap'],title)
    ax.axis(lim)
    for obj in meta['collisions']:
        if obj['name'].startswith(('high_wall_','limit_frame_pillar_')):
            x0,y0,_=obj['min']
            x1,y1,_=obj['max']
            ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,ec='#111c27',lw=1.1,fill=False))
    ax.set_xticks([.6,1,1.4] if left<.7 else [1.6,2,2.4])
    ax.set_yticks([-2.4,-2,-1.6] if left<.7 else [1.6,2,2.4])
fig.text(.54,.024,'局部黑线为独立碰撞轮廓。灰色未知格仍需单独判定。',fontsize=11)
fig.savefig(out/'compare_r07.png',dpi=170)
plt.close(fig)

fig=plt.figure(figsize=(15,8.4))
fig.text(.06,.928,'场地几何复核    /    6 根绕桩与 4 根限高架立柱',fontsize=20,weight='bold')
fig.text(.06,.873,'底图来自随包高程 CSV，黑线来自 elevation.yaml 的碰撞几何，红色来自实收 obstacle_mask。',fontsize=12)
z=np.loadtxt(pkg/'maps/elevation.csv',delimiter=',')
for rect,lim in [([.055,.405,.89,.43],bounds),([.055,.062,.895,.28],(.12,6.47,-2.60,-1.49))]:
    ax=fig.add_axes(rect)
    ax.imshow(z,cmap='Blues',origin='lower',extent=bounds,interpolation='nearest')
    ax.imshow(np.ma.masked_less(data['obstacle_mask'],1),cmap=ListedColormap([red]),
              origin='lower',extent=bounds,interpolation='nearest',alpha=.8)
    for obj in meta['collisions']:
        name=obj['name']
        if not name.startswith(('L_pile_', 'limit_frame_pillar_', 'high_wall_')):
            continue
        a,b,_=obj['min']
        c,d,_=obj['max']
        kw=dict(fill=False,lw=1,edgecolor='#142135')
        patch=Circle(((a+c)/2,(b+d)/2),(c-a)/2,**kw) if obj['geometry']=='cylinder' else Rectangle((a,b),c-a,d-b,**kw)
        ax.add_patch(patch)
    ax.axis(lim)
    ax.set_ylabel('Y (m)')
    ax.set_xlabel('X (m)')
fig.savefig(out/'overlay_r07.png',dpi=160)
