"""从原始层生成验收图，统一世界视野、方向与色标，严禁插值平滑边界。"""
import sys
from pathlib import Path
import numpy as np
import matplotlib as mpl
mpl.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib import font_manager as fm
from verify_o07 import aligned, FINAL, HARD, OB, TS, SOFT, X0, X1, Y0, Y1, x, y, Q

mpl.rcParams.update({"font.family":"DejaVu Sans",
                     "axes.unicode_minus":False, "axes.spines.top":False,
                     "axes.spines.right":False,"axes.edgecolor":"#a5b3be",
                     "text.color":"#102f47","axes.titlelocation":"left",
                     "xtick.color":"#425c6a","ytick.color":"#425c6a","font.size":11})
# Ubuntu 22.04 的 Matplotlib 版本不支持按字形回退。
font = next((p for p in ["/mnt/c/Windows/Fonts/msyh.ttc",
                         "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"]
             if Path(p).is_file()), None)
if not font:
    raise RuntimeError("需要微软雅黑或 Noto Sans CJK")
zh=fm.FontProperties(fname=font,size=12)


def title(ax,s):
    ax.set_title(s,fontproperties=zh,pad=8)


def save(fig,name):
    fig.savefig(root/(name+".png"),dpi=155,bbox_inches="tight",pad_inches=.14)
    plt.close(fig)


def draw(ax,v,hi=254,cmap="magma",lim=None):
    im=ax.imshow(v,origin="lower",interpolation="nearest",extent=[X0,X1,Y0,Y1],
                 cmap=cmap,vmin=0,vmax=hi)
    if lim:
        ax.axis(lim)
    ax.tick_params(labelsize=9,length=2)
    return im


def maps(groups):
    fig,axes=plt.subplots(3,2,figsize=(13,8.6),constrained_layout=True)
    for row,(g,desc,z) in enumerate(zip("ABC",["原图","仅扩图","独立边界软层"],groups)):
        for ax,layer,caption in zip(axes[row],[SOFT,FINAL],["边界软层","最终原始代价"]):
            im=draw(ax,z[layer])
            title(ax,f"{g}  {desc}   /   {caption}")
            ax.set_xticks(range(-6,7,2))
            ax.set_yticks([-2,0,2])
    fig.colorbar(im,ax=axes.ravel().tolist(),shrink=.9,ticks=[0,25,50,100,150,200,254])
    save(fig,"abc")
    a,b,c=groups
    fig,axes=plt.subplots(3,2,figsize=(13.5,8.8),constrained_layout=True)
    levels=np.where(c[HARD]==254,2,(c[HARD]==253).astype(int))
    panels=[
        ("硬区依据   /   场外格心距离 (m)",c["boundary_distance"],2.55,"viridis"),
        ("软层依据   /   真实边线距离 (m)",c["boundary_line_distance"],2.55,"viridis"),
        ("硬区   /   0 普通     1 内切区     2 实体",levels,2,
         ListedColormap(["#eef3f5","#344566","#eb623e"])),
        ("边界软层降幅   /   B − C",b[SOFT]-c[SOFT],252,"inferno"),
        ("仅扩图   /   A − B 最终值",a[FINAL]-b[FINAL],134,"magma"),
        ("更换软层   /   B − C 最终值",b[FINAL]-c[FINAL],134,"magma")]
    for ax,(label,v,hi,cmap) in zip(axes.flat,panels):
        title(ax,label)
        im=draw(ax,v,hi,cmap)
        fig.colorbar(im,ax=ax,shrink=.79,ticks=[0,1,2] if hi==2 else None)
    save(fig,"layers")


def detail(groups):
    fig,axes=plt.subplots(3,2,figsize=(14,7),constrained_layout=True)
    for i,z in enumerate(groups):
        for j,(bounds,desc,cuts) in enumerate([
            ((2.9,6.5,-2.6,-1.5),"右下绕桩",[3.7625,4.2125]),
            ((-6.75,-3.95,-2.6,-1.74),"左下平台和楼梯",[-6.2125,-5.5875])]):
            ax=axes[i,j]
            im=draw(ax,z[FINAL],254,"magma",bounds)
            title(ax,"ABC"[i]+"   /   "+desc)
            for cut in cuts:
                ax.plot([cut,cut],[-2.6,-2.0],color="#5cebe4",lw=1.3,ls="--")
            ax.contour(x,y,z[HARD]>0,levels=[.5],colors=["white"],linewidths=.65)
            ax.set_yticks([-2.5,-2.25,-2,-1.75])
    fig.colorbar(im,ax=axes.ravel().tolist(),shrink=.8,ticks=[0,25,50,100,150,200,254])
    save(fig,"roi")


def profiles(b,c):
    fig,axes=plt.subplots(3,2,figsize=(13.3,9.2),constrained_layout=True)
    for ax,(label,cut,east) in zip(axes.flat,[
        ("桩间",3.7625,False),("正对南侧桩",4.2125,False),
        ("正对东侧桩",-1.9875,True),("平台间", -5.5875,False),
        ("轮胎",-2.7875,False),("无遮挡直边",2.3125,False)]):
        idx=(np.argmin(abs(y-cut)),slice(-1,-21,-1)) if east else (slice(24),np.argmin(abs(x-cut)))
        axis="y" if east else "x"
        title(ax,f"{label}    /    {axis} = {cut:.4f} m")
        for v,col,ls,lw,txt in [
                (b[FINAL],"#b94e11","-",2.3,"A = B"),
                (c[FINAL],"#007670","-",2.5,"C"),
                (c[SOFT],"#62b6c5","--",1.5,"C 边界"),
                (c[OB],"#763c99",":",2.2,"实体"),
                (c[TS],"#4d638b","-.",1.7,"地形")]:
            line=v[idx]
            ax.stairs(line,np.arange(line.size+1)*Q,color=col,lw=lw,ls=ls,label=txt,baseline=None)
        for i in np.where(c[HARD][idx]>0)[0]:
            ax.axvspan(i*Q,(i+1)*Q,color="#d8dfe5",lw=0,zorder=0)
        ax.set(xlim=(0,len(line)*Q),ylim=(-4,265),yticks=[0,25,50,100,150,200,254])
        ax.grid(axis="y",alpha=.23)
        ax.tick_params(labelsize=9)
    axes[2,0].set_xlabel("距南边线 (m)",fontproperties=zh)
    axes[2,1].set_xlabel("距南边线 (m)",fontproperties=zh)
    axes[2,1].legend(loc="upper right",ncol=2,prop=zh,framealpha=.95)
    save(fig,"profiles")


if __name__=="__main__":
    root=Path(sys.argv[1])
    groups=[aligned(root,k) for k in "ABC"]
    maps(groups)
    detail(groups)
    profiles(groups[1],groups[2])
