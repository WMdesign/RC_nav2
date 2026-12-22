"""逐格原值对照。全图、放大图均采用 map 米坐标，左下角为原点方向。"""
import sys
from pathlib import Path

import matplotlib as mpl
mpl.use("Agg")
from matplotlib import pyplot as plt, font_manager
from matplotlib.colors import ListedColormap, LinearSegmentedColormap, Normalize
from matplotlib.patches import Rectangle, Polygon
import numpy as np

from verify_o08 import (Q, X, Y, X0, X1, Y0, Y1, FINAL, SOFT, GROUPS, FIELD, arrays)

font=next(p for p in ("/mnt/c/Windows/Fonts/msyh.ttc",
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc") if Path(p).is_file())
zh=font_manager.FontProperties(fname=font,size=11)
mpl.rcParams.update({"font.family":"DejaVu Sans","axes.spines.top":False,"axes.spines.right":False,
    "axes.edgecolor":"#92a7b4","axes.unicode_minus":False,"text.color":"#122d40",
    "xtick.color":"#446074","ytick.color":"#446074","font.size":10})
EXT=(-7.75,7.5,-3.6,3.5)
COLORS=["#344661","#148a91","#dd531a","#8854ad"]
COST=ListedColormap(list(LinearSegmentedColormap.from_list("terrain",[
    "#f3f7f3","#85cdbc","#2d9c9d","#286590","#353266","#771845"],253)(np.linspace(0,1,253)))
    +["#283242","#090f16","#bd8dc9"])
HARD=ListedColormap(["#f1f4f5","#2e7998","#dd6b30","#982456","#d4dfe6"])
XGREEN="#16c6b2"
YELLOW="#ffb000"


def finish(fig,out):
    fig.savefig(out,dpi=156,bbox_inches="tight",pad_inches=.13,facecolor="white")
    plt.close(fig)


def outline(ax,d):
    for step,color,style in [(d,XGREEN,"-"),(0,YELLOW,"--")]:
        ax.add_patch(Rectangle((X0-step,Y0-step),X1-X0+2*step,Y1-Y0+2*step,
            linewidth=1.45,linestyle=style,edgecolor=color,fill=False))


def maps(root,data,name,key="final",bounds=EXT):
    ratio=(bounds[3]-bounds[2])/(bounds[1]-bounds[0])
    fig,axes=plt.subplots(2,2,figsize=(13,12*ratio+1.9),layout="constrained")
    ticks=[0,50,100,150,200,252]
    for ax,(g,d) in zip(axes.flat,GROUPS.items()):
        z,a=data[g]
        cm,low,high=COST,-.5,255.5
        if key=="final":
            v=z[FINAL]
        elif key=="hard":
            v=np.where(~a["Fd"],4,a["boundary_hard"].astype(int)+2*a["entity_hard"])
            cm,low,high,ticks=HARD,-.5,4.5,None
        elif key=="soft":
            v=z[SOFT]
            cm,low,high,ticks="magma",0,100,[0,25,50,75,100]
        elif key=="softdiff":
            v=a["delta_boundary_soft"]
            cm,low,high,ticks="RdBu_r",-100,100,[-100,-50,0,50,100]
        elif key=="delta":
            v=a["delta_final"]
            cm,low,high,ticks="Blues_r",-254,0,[-254,-200,-150,-100,-50,0]
        elif key=="release":
            v=a["released"].astype(int)+2*a["added"].astype(int)
            cm=ListedColormap(["#eff3f4","#146988","#c3ded4","#de692f"])
            low,high,ticks=-.5,3.5,None
        im=ax.imshow(v,extent=EXT,origin="lower",interpolation="nearest",cmap=cm,vmin=low,vmax=high)
        if key in ("final","hard","release"):
            outline(ax,d)
        ax.set(xlim=bounds[:2],ylim=bounds[2:])
        ax.set_title("%s    /    d = %.2f m"%(g,d),loc="left",weight="bold",pad=6)
        if name=="piles":
            ax.plot([4.2125]*2,[-2.9,-2.0],ls=":",lw=1.5,c="#ef6351")
            ax.plot([6.,6.8],[-1.9875]*2,ls=":",lw=1.5,c="#ef6351")
        if name in ("platform","tire"):
            for u in ([-5.5875,-5.4375] if name=="platform" else [-2.7875,-2.7125]):
                ax.plot([u,u],[-2.9,-2.],ls=":",lw=1.5,c="#ef6351")
    if ticks is not None:
        bar=fig.colorbar(im,ax=axes,orientation="horizontal",shrink=.69,aspect=50,pad=.04,ticks=ticks)
        if key=="final":
            # 253/254/255 为专用码，单列在图注中。
            bar.ax.set_title("原始代价  0–252      深灰 253 内切禁行      黑 254 场外或实体      紫 255 未知",fontproperties=zh)
    else:
        labels=(["已知区与未知区底图","边界硬区","实体硬区","重叠","Fd 外"] if key=="hard"
                else ["其余格","F0 内释放","新增带仍硬","新增带释放"])
        fig.legend([Rectangle((0,0),1,1,color=cm(i)) for i in range(len(labels))],labels,
                ncol=len(labels),loc="upper center",bbox_to_anchor=(.5,-.025),frameon=False,prop=zh)
    finish(fig,root/(name+".png"))


def section_plot(root,data):
    fig,axs=plt.subplots(3,2,figsize=(13,8.8),layout="constrained")
    for ax,(title,pos,east) in zip(axs.flat,[("南侧正对桩",4.2125,0),("东侧正对桩",-1.9875,1),
               ("南柱",.5875,0),("平台间",-5.5875,0),("轮胎代表截面",-2.7875,0),("轮胎断点",-2.7125,0)]):
        depth=X1-X if east else Y-Y0
        idx=np.argmin(abs((Y if east else X)-pos))
        for color,(g,(z,_)),ls in zip(COLORS,data.items(),[":","-.","-","--"]):
            value=z[FINAL][idx,:] if east else z[FINAL][:,idx]
            ax.step(depth,value,where="mid",color=color,ls=ls,label=g,lw=1.8)
        ax.axvline(0,c="#dca318",lw=1.3)
        for k in (50,100):
            ax.axhline(k,c="#90a5b3",lw=.7,ls=":")
        ax.set(xlim=(-.32,.5 if east else .6),ylim=(-6,270),yticks=[0,50,100,150,200,254])
        ax.set_title(title+"    "+("y" if east else "x")+" = %.4f m"%pos,loc="left",fontproperties=zh)
    fig.legend(*axs.flat[0].get_legend_handles_labels(),ncol=4,loc="upper center",
               bbox_to_anchor=(.5,1.055),frameon=False)
    fig.supxlabel("格心距 F0 的有向距离（m）    负值为原线外",fontproperties=zh)
    finish(fig,root/"profiles.png")


def pillar(root,data):
    fig,axs=plt.subplots(1,2,figsize=(12,5),layout="constrained")
    hull=np.array(FIELD["robot"]["vertices"])
    for ax,yaw in zip(axs,(0,180)):
        z,_=data["C"]
        ax.imshow(z[FINAL],extent=EXT,origin="lower",cmap=COST,vmin=-.5,vmax=255.5,interpolation="nearest")
        p=np.array([.5875,-2.6875])
        poly=hull*(1 if yaw==0 else -1)+p
        ax.add_patch(Polygon(poly,edgecolor="#ff7386",facecolor="#ff738622",lw=2.3))
        ax.add_patch(Rectangle((.56,-2.46),.04,.04,edgecolor="white",fill=True,facecolor="#ef482f",lw=.9))
        ax.scatter(*p,c="white",edgecolor="#343f4c",s=50)
        outline(ax,.3)
        ax.set(xlim=(-.01,1.15),ylim=(-3.04,-2.18))
        ax.set_title(("朝东 0°   凸包碰柱" if yaw==0 else "朝西 180°   此格凸包避柱")+
              "    越 F0 %.2f cm"%((Y0-poly[:,1].min())*100),loc="left",fontproperties=zh)
    finish(fig,root/"hull.png")


if __name__=="__main__":
    root=Path(sys.argv[1])
    data={g:(arrays(root/g/"layers.npz"),arrays(root/g/"diagnostic.npz")) for g in GROUPS}
    for mode in ("final","hard","soft","softdiff","delta","release"):
        maps(root,data,mode,mode)
    for name,bounds in {"piles":(2.78,7.,-3.06,.34),"posts":(.04,1.96,-3.02,-2.04),
            "platform":(-7.14,-3.88,-3.,-1.61),"tire":(-3.32,-.68,-3.,-1.61)}.items():
        maps(root,data,name,bounds=bounds)
    section_plot(root,data)
    pillar(root,data)
    print("12 numerical figures exported",root)
